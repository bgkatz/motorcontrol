/*
 * boot_proto.c - the CAN update protocol (see docs/can_bootloader.md).
 *
 * The host drives: it sends one thing and waits for the reply, so nothing
 * arrives while flash is being erased or programmed (which stalls the CPU
 * and would overrun the receive FIFO).  A block's data frames are only
 * buffered in RAM; flash is touched at BLOCK_END, once the block's byte
 * count and CRC have checked out.  Every command can be repeated safely,
 * so the host's answer to any timeout or error is to send it again.
 */
#include <string.h>
#include "boot_core.h"
#include "boot_crc.h"

static uint32_t get_u32(const uint8_t *p){
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_u32(uint8_t *p, uint32_t v){
	p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static void reply(uint8_t cmd, uint8_t status){
	uint8_t r[2] = {cmd, status};
	port_can_send(r, 2);
}

static void reply_u32(uint8_t cmd, uint8_t status, uint32_t value){
	uint8_t r[6] = {cmd, status};
	put_u32(&r[2], value);
	port_can_send(r, 6);
}

static void get_info(uint8_t index){
	const boot_image_header_t *h = boot_image_header(BOOT_MAIN_BASE);
	uint32_t uid[3], value = 0xFFFFFFFFu;
	uint8_t extra = 0, status = BOOT_ST_OK;
	switch(index){
		case BOOT_INFO_MODE:
			value = BOOT_PROTO_VERSION | (BOOT_MAX_FRAME << 8) | ((uint32_t)BOOT_MAX_BLOCK << 16);
			extra = boot.mode;
			break;
		case BOOT_INFO_BOARD:
			value = BOOT_BOARD_ID;
			extra = (boot.main_ok ? BOOT_FLAG_MAIN_VALID : 0) | (boot.main_stamped ? BOOT_FLAG_MAIN_STAMPED : 0)
					| (boot.staged_ok ? BOOT_FLAG_STAGED : 0);
			break;
		case BOOT_INFO_SLOT_SIZE:	value = BOOT_SLOT_SIZE; break;
		case BOOT_INFO_APP_VERSION:	if(boot.main_ok){value = h->version.u;} break;
		case BOOT_INFO_APP_CRC:		if(boot.main_ok){value = h->crc;} break;
		case BOOT_INFO_APP_SIZE:	if(boot.main_ok){value = h->size;} break;
		case BOOT_INFO_UID0:
		case BOOT_INFO_UID1:
		case BOOT_INFO_UID2:		port_get_uid(uid); value = uid[index - BOOT_INFO_UID0]; break;
		case BOOT_INFO_BL_VERSION:	value = BOOT_VERSION; break;
		default:					status = BOOT_ST_BAD_ARG; break;
	}
	uint8_t r[8] = {BOOT_CMD_GET_INFO, status, index};
	put_u32(&r[3], value);
	r[7] = extra;
	port_can_send(r, 8);
}

static void data_frame(uint8_t seq, const uint8_t *payload, uint8_t n){
	if(!boot.blk.active){return;}
	if(seq == boot.blk.seq){
		if((n == 0) || (boot.blk.rx + n > boot.blk.len)){boot.blk.error = 1; return;}
		memcpy(&boot.blk.buf[boot.blk.rx], payload, n);
		boot.blk.rx += n;
		boot.blk.seq++;
	}
	else if((uint8_t)(seq + 1) == boot.blk.seq){
		/* The previous frame again: CAN can deliver a frame twice when the
		 * sender sees an error in the last bit and retransmits.  Harmless */
	}
	else{
		boot.blk.error = 1;		// a frame went missing
	}
}

static uint8_t block_end(uint32_t crc){
	if(!boot.blk.active){return BOOT_ST_BLOCK;}
	boot.blk.active = 0;
	if(boot.blk.error || (boot.blk.rx != boot.blk.len)){return BOOT_ST_BLOCK;}
	if(boot_crc32(0, boot.blk.buf, boot.blk.len) != crc){return BOOT_ST_CRC;}

	uint32_t addr = BOOT_STAGING_BASE + boot.blk.offset;
	if(memcmp(BOOT_FLASH_PTR(addr), boot.blk.buf, boot.blk.len) == 0){return BOOT_ST_OK;}	// repeat of a block that already landed
	if(!boot_is_blank(addr, boot.blk.len)){return BOOT_ST_NOT_ERASED;}
	if(boot_flash_program(addr, boot.blk.buf, boot.blk.len)){return BOOT_ST_FLASH;}
	if(memcmp(BOOT_FLASH_PTR(addr), boot.blk.buf, boot.blk.len) != 0){return BOOT_ST_FLASH;}
	return BOOT_ST_OK;
}

void boot_proto_handle(const uint8_t *data, uint8_t len){
	if(len == 0){return;}
	uint8_t cmd = data[0];

	if(cmd & BOOT_CMD_DATA){
		if(boot.mode == BOOT_MODE_UPDATE){data_frame(cmd & 0x7F, &data[1], len - 1);}
		return;
	}
	if(cmd == BOOT_CMD_GET_INFO){
		if(len == 2){get_info(data[1]);}
		else{reply(cmd, BOOT_ST_BAD_CMD);}
		return;		// polling doesn't hold the node in update mode
	}
	if(cmd == BOOT_CMD_ENTER){
		if(len != 5){reply(cmd, BOOT_ST_BAD_CMD);}
		else if(get_u32(&data[1]) != BOOT_KEY){reply(cmd, BOOT_ST_BAD_KEY);}
		else{
			boot.mode = BOOT_MODE_UPDATE;
			boot.t_last_cmd = port_millis();
			reply(cmd, BOOT_ST_OK);
		}
		return;
	}
	if(boot.mode != BOOT_MODE_UPDATE){
		reply(cmd, BOOT_ST_WRONG_STATE);
		return;
	}
	boot.t_last_cmd = port_millis();

	switch(cmd){
		case BOOT_CMD_ERASE:{
			if(len != 5){reply(cmd, BOOT_ST_BAD_CMD); break;}
			uint32_t n = get_u32(&data[1]);
			if((n == 0) || (n > BOOT_SLOT_SIZE)){reply(cmd, BOOT_ST_BAD_ARG); break;}
			n = (n + 7) & ~7u;
			boot.blk.active = 0;
			boot.staged_ok = 0;
			boot.erased_len = 0;
			if(boot_flash_erase(BOOT_STAGING_BASE, n)){reply(cmd, BOOT_ST_FLASH); break;}
			boot.erased_len = n;
			boot.t_last_cmd = port_millis();
			reply(cmd, BOOT_ST_OK);
			break;
		}
		case BOOT_CMD_BLOCK_BEGIN:{
			if(len != 7){reply(cmd, BOOT_ST_BAD_CMD); break;}
			uint32_t offset = get_u32(&data[1]);
			uint32_t n = (uint32_t)data[5] | ((uint32_t)data[6] << 8);
			boot.blk.active = 0;
			if(boot.erased_len == 0){reply(cmd, BOOT_ST_WRONG_STATE); break;}
			if((n == 0) || (n > BOOT_MAX_BLOCK) || (n & 7) || (offset & 7)
					|| (offset > boot.erased_len) || (n > boot.erased_len - offset)){reply(cmd, BOOT_ST_BAD_ARG); break;}
			boot.staged_ok = 0;
			boot.blk.offset = offset;
			boot.blk.len = n;
			boot.blk.rx = 0;
			boot.blk.seq = 0;
			boot.blk.error = 0;
			boot.blk.active = 1;
			reply(cmd, BOOT_ST_OK);
			break;
		}
		case BOOT_CMD_BLOCK_END:{
			if(len != 5){reply(cmd, BOOT_ST_BAD_CMD); break;}
			uint8_t st = block_end(get_u32(&data[1]));
			reply_u32(cmd, st, boot.blk.offset + ((st == BOOT_ST_OK) ? boot.blk.len : 0));
			break;
		}
		case BOOT_CMD_FINALIZE:{
			if(len != 1){reply(cmd, BOOT_ST_BAD_CMD); break;}
			int stamped;
			uint8_t st = boot_image_check(BOOT_STAGING_BASE, &stamped);
			if((st == BOOT_ST_OK) && !stamped){st = BOOT_ST_BAD_IMAGE;}		// no CRC, no install
			boot.blk.active = 0;
			boot.staged_ok = (st == BOOT_ST_OK);
			reply_u32(cmd, st, boot_image_header(BOOT_STAGING_BASE)->crc);
			break;
		}
		case BOOT_CMD_BOOT:
			if(len != 5){reply(cmd, BOOT_ST_BAD_CMD); break;}
			if(get_u32(&data[1]) != BOOT_KEY){reply(cmd, BOOT_ST_BAD_KEY); break;}
			if(!boot.staged_ok && !boot.main_ok){reply(cmd, BOOT_ST_NO_IMAGE); break;}
			reply(cmd, BOOT_ST_OK);
			port_reset();		// a staged image is installed on the way back up
			break;
		default:
			reply(cmd, BOOT_ST_BAD_CMD);
			break;
	}
}
