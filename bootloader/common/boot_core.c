/*
 * boot_core.c - boot decision, image validation, staged-image install.
 * MCU-independent; runs unchanged in the PC simulation (bootloader/sim).
 */
#include <string.h>
#include "boot_core.h"
#include "boot_crc.h"

boot_state_t boot;

static uint32_t flash_word(uint32_t addr){
	uint32_t w;
	memcpy(&w, BOOT_FLASH_PTR(addr), 4);
	return w;
}

const boot_image_header_t *boot_image_header(uint32_t base){
	return (const boot_image_header_t *)BOOT_FLASH_PTR(base + BOOT_HDR_OFFSET);
}

/* Cheap checks: header present, and the vectors are those of an image
 * linked to run from the main slot (a staged image is checked against the
 * main slot too - that's where it will run) */
static int image_plausible(uint32_t base){
	uint32_t sp = flash_word(base), pc = flash_word(base + 4);
	if(boot_image_header(base)->magic != BOOT_HDR_MAGIC){return 0;}
	if((sp < BOOT_RAM_BASE) || (sp > BOOT_RAM_END) || (sp & 3)){return 0;}
	if(!(pc & 1) || (pc < BOOT_MAIN_BASE) || (pc >= BOOT_MAIN_BASE + BOOT_SLOT_SIZE)){return 0;}
	return 1;
}

uint8_t boot_image_check(uint32_t base, int *stamped){
	const boot_image_header_t *h = boot_image_header(base);
	*stamped = 0;
	if(!image_plausible(base)){return BOOT_ST_BAD_IMAGE;}
	if(h->board_id != BOOT_BOARD_ID){return BOOT_ST_WRONG_BOARD;}
	if((h->size == BOOT_HDR_UNSTAMPED) && (h->crc == BOOT_HDR_UNSTAMPED)){return BOOT_ST_OK;}	// debugger-flashed
	if((h->size < BOOT_HDR_OFFSET + sizeof(*h)) || (h->size > BOOT_SLOT_SIZE) || (h->size & 7)){return BOOT_ST_BAD_IMAGE;}
	if((flash_word(base + 4) - BOOT_MAIN_BASE) >= h->size){return BOOT_ST_BAD_IMAGE;}

	const uint8_t *p = BOOT_FLASH_PTR(base);
	uint32_t crc = boot_crc32(0, p, BOOT_HDR_CRC_OFFSET);
	port_watchdog_kick();
	crc = boot_crc32(crc, p + BOOT_HDR_CRC_OFFSET + 4, h->size - BOOT_HDR_CRC_OFFSET - 4);
	if(crc != h->crc){return BOOT_ST_CRC;}
	*stamped = 1;
	return BOOT_ST_OK;
}

int boot_is_blank(uint32_t addr, uint32_t len){
	const uint8_t *p = BOOT_FLASH_PTR(addr);
	for(uint32_t i = 0; i < len; i++){
		if(p[i] != 0xFF){return 0;}
	}
	return 1;
}

/* The only route to the port's flash functions.  The config sectors, the
 * reserved sectors and the bootloader itself are unreachable from here,
 * whatever the protocol layer is asked to do. */
static int in_slot(uint32_t addr, uint32_t len, uint32_t base){
	return (addr >= base) && (len <= BOOT_SLOT_SIZE) && ((addr - base) <= (BOOT_SLOT_SIZE - len));
}

static int writable(uint32_t addr, uint32_t len){
	return (len > 0) && (in_slot(addr, len, BOOT_STAGING_BASE) || in_slot(addr, len, BOOT_MAIN_BASE));
}

int boot_flash_erase(uint32_t addr, uint32_t len){
	if(!writable(addr, len)){return -1;}
	if(boot_is_blank(addr, len)){return 0;}		// makes a repeated ERASE instant
	port_watchdog_kick();
	if(port_flash_erase(addr, len)){return -1;}
	port_watchdog_kick();
	return boot_is_blank(addr, len) ? 0 : -1;
}

int boot_flash_program(uint32_t addr, const uint8_t *data, uint32_t len){
	if(!writable(addr, len) || (addr & 7) || (len & 7)){return -1;}
	port_watchdog_kick();
	return port_flash_program(addr, data, len);
}

/* Overwrite the staged header with zeros (programming zeros over programmed
 * flash is legal on both F4 and G4), so the staging slot stops being a
 * valid image.  Without this, a debugger-flashed image in the main slot
 * would be replaced by whatever was last staged. */
static void staging_invalidate(void){
	static const uint8_t zeros[8] = {0};
	boot_flash_program(BOOT_STAGING_BASE + BOOT_HDR_OFFSET, zeros, sizeof(zeros));
}

/* If the staging slot holds a complete, CRC-checked image, make the main
 * slot match it.  Safe to interrupt anywhere: staging stays valid until
 * the main slot has been verified, so the next boot just does this again. */
static void install_staged(void){
	int stamped, main_stamped;
	if((boot_image_check(BOOT_STAGING_BASE, &stamped) != BOOT_ST_OK) || !stamped){return;}
	const boot_image_header_t *s = boot_image_header(BOOT_STAGING_BASE);
	const boot_image_header_t *m = boot_image_header(BOOT_MAIN_BASE);
	uint32_t size = s->size, crc = s->crc;

	int same = (boot_image_check(BOOT_MAIN_BASE, &main_stamped) == BOOT_ST_OK) && main_stamped
			&& (m->size == size) && (m->crc == crc);
	if(!same){
		if(boot_flash_erase(BOOT_MAIN_BASE, BOOT_SLOT_SIZE)){return;}
		for(uint32_t off = 0; off < size; off += 256){
			uint32_t n = (size - off < 256) ? (size - off) : 256;
			if(boot_flash_program(BOOT_MAIN_BASE + off, BOOT_FLASH_PTR(BOOT_STAGING_BASE + off), n)){return;}
		}
		if((boot_image_check(BOOT_MAIN_BASE, &main_stamped) != BOOT_ST_OK) || !main_stamped
				|| (m->size != size) || (m->crc != crc)){return;}
	}
	staging_invalidate();
}

static void launch_app(void){
	/* Go through a reset so the app starts from pristine hardware:
	 * boot_early() picks this up before anything is initialised */
	port_req_write(BOOT_REQ_RUN_APP);
	port_reset();
}

void boot_early(void){
	if(port_req_read() == BOOT_REQ_RUN_APP){
		port_req_write(0);
		/* Fully validated a few milliseconds ago, before the reset */
		if(image_plausible(BOOT_MAIN_BASE)){port_jump(BOOT_MAIN_BASE);}
	}
}

void boot_startup(void){
	uint32_t req = port_req_read();
	port_req_write(0);

	uint8_t node_id = boot.node_id;		// set by main() before port_init
	memset(&boot, 0, sizeof(boot));
	boot.node_id = node_id;

	install_staged();

	int stamped;
	boot.main_ok = (boot_image_check(BOOT_MAIN_BASE, &stamped) == BOOT_ST_OK);
	boot.main_stamped = (uint8_t)stamped;
	boot.mode = ((req == BOOT_REQ_STAY) || !boot.main_ok) ? BOOT_MODE_UPDATE : BOOT_MODE_WINDOW;
	boot.t_start = boot.t_last_cmd = port_millis();
}

void boot_poll(void){
	uint8_t data[BOOT_MAX_FRAME], len;
	port_watchdog_kick();
	while(port_can_recv(data, &len)){boot_proto_handle(data, len);}

	uint32_t now = port_millis();
	if(boot.mode == BOOT_MODE_WINDOW){
		port_led(1);
		if((now - boot.t_start) >= BOOT_WINDOW_MS){launch_app();}
	}
	else{
		port_led(((now / 100) & 1));		// 5 Hz blink: waiting for firmware
		if(boot.main_ok && ((now - boot.t_last_cmd) >= BOOT_IDLE_MS)){launch_app();}
	}
}
