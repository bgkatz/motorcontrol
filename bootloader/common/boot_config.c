/*
 * boot_config.c - find this node's CAN ID in the application's stored config.
 *
 * Strictly read-only.  Mirrors preference_writer_load() in the application:
 * a config block is [magic][layout version][sequence][crc][320 payload
 * words], the CRC is the STM32 CRC unit's over the sequence word and the
 * payload, and the newest valid block of a pair wins.  CAN_ID is
 * __int_reg[1], the second payload word.
 */
#include <string.h>
#include "boot_core.h"
#include "boot_crc.h"

#define CONFIG_MAGIC		0x434F4E46u		// 'CONF'
#define CONFIG_VERSION		1
#define OFFS_SEQUENCE		2
#define OFFS_CRC			3
#define OFFS_PAYLOAD		4
#define N_PAYLOAD_WORDS		320
#define PAYLOAD_CAN_ID		1
#define DEFAULT_NODE_ID		1				// what the application uses on an erased chip

static uint32_t word(uint32_t base, uint32_t index){
	uint32_t w;
	memcpy(&w, BOOT_FLASH_PTR(base + 4*index), 4);
	return w;
}

static int block_valid(uint32_t base, uint32_t *sequence){
	if((word(base, 0) != CONFIG_MAGIC) || (word(base, 1) != CONFIG_VERSION)){return 0;}
	uint32_t crc = boot_crc_stm32(0xFFFFFFFFu, word(base, OFFS_SEQUENCE));
	for(int i = 0; i < N_PAYLOAD_WORDS; i++){crc = boot_crc_stm32(crc, word(base, OFFS_PAYLOAD + i));}
	if(crc != word(base, OFFS_CRC)){return 0;}
	*sequence = word(base, OFFS_SEQUENCE);
	return 1;
}

/* Newest valid block of a pair, or 0 */
static uint32_t newest(uint32_t a, uint32_t b){
	uint32_t seq_a = 0, seq_b = 0;
	int va = block_valid(a, &seq_a), vb = block_valid(b, &seq_b);
	if(va && vb){return (seq_b > seq_a) ? b : a;}
	return va ? a : (vb ? b : 0);
}

uint8_t boot_config_node_id(void){
	uint32_t id = 0xFFFFFFFFu;
	uint32_t base = newest(BOOT_CONFIG_A, BOOT_CONFIG_B);
	if(!base){base = newest(BOOT_CONFIG_OLD_A, BOOT_CONFIG_OLD_B);}		// board not migrated yet
	if(base){
		id = word(base, OFFS_PAYLOAD + PAYLOAD_CAN_ID);
	}
	else if(boot_image_header(BOOT_CONFIG_OLD_A)->magic != BOOT_HDR_MAGIC){
		/* Pre-CRC firmware stored the raw registers at the sector base.  An
		 * erased sector or anything else implausible falls out below */
		id = word(BOOT_CONFIG_OLD_A, PAYLOAD_CAN_ID);
	}
	return (id <= 127) ? (uint8_t)id : DEFAULT_NODE_ID;
}
