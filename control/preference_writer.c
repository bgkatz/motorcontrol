/*
 * preference_writer.c
 *
 *  Created on: Apr 13, 2020
 *      Author: ben
 */

#include <string.h>
#include "preference_writer.h"
#include "user_config.h"
#include "platform/nvm.h"

/* The block format below is mirrored in bootloader/common/boot_config.c: the
 * bootloader reads the newest block (read-only) to learn its node ID.  Where
 * the two config slots are, and how they are erased and written, is the
 * board's business (platform/nvm.h) */
#define N_SECTORS			2

#define CONFIG_MAGIC		0x434F4E46	// 'CONF'
#define CONFIG_VERSION		1
#define N_INT_REG			256
#define N_FLOAT_REG			64

/* Word offsets within a stored block */
#define OFFS_MAGIC			0
#define OFFS_VERSION		1
#define OFFS_SEQUENCE		2
#define OFFS_CRC			3
#define OFFS_PAYLOAD		4
#define N_PAYLOAD_WORDS		(N_INT_REG + N_FLOAT_REG)

static uint32_t block[OFFS_PAYLOAD + N_PAYLOAD_WORDS];	// a block being assembled for a save

/* The block CRC is the one the STM32F4's CRC unit computes (CRC-32
 * 0x04C11DB7, a word at a time, MSB first, no reflection, no final XOR),
 * over the sequence word and the payload.  That fixes the stored format, and
 * the bootloader checks it the same way (boot_crc_stm32).  It is computed in
 * software: it runs only at boot and on a save, and the hardware unit drops
 * a word written in the instruction after its reset, so whether a block
 * validated depended on what code the compiler put between the two */
static uint32_t crc_word(uint32_t crc, uint32_t w){
	crc ^= w;
	for(int i = 0; i < 32; i++){crc = (crc & 0x80000000u) ? ((crc << 1) ^ 0x04C11DB7u) : (crc << 1);}
	return crc;
}

static uint32_t block_crc(uint32_t sequence, const uint32_t *payload){
	uint32_t crc = crc_word(0xFFFFFFFFu, sequence);
	for(int i = 0; i < N_PAYLOAD_WORDS; i++){crc = crc_word(crc, payload[i]);}
	return crc;
}

static int block_valid(const uint32_t *b, uint32_t *sequence){
	if(b[OFFS_MAGIC] != CONFIG_MAGIC){return 0;}
	if(b[OFFS_VERSION] != CONFIG_VERSION){return 0;}
	if(block_crc(b[OFFS_SEQUENCE], &b[OFFS_PAYLOAD]) != b[OFFS_CRC]){return 0;}
	*sequence = b[OFFS_SEQUENCE];
	return 1;
}

/* Index of the newest valid block of a sector pair, or -1 */
static int newest_valid(const uint32_t *(*slot)(int), uint32_t *sequence){
	uint32_t seq[N_SECTORS];
	int valid[N_SECTORS];
	for(int s = 0; s < N_SECTORS; s++){valid[s] = block_valid(slot(s), &seq[s]);}

	int src = -1;
	if(valid[0] && valid[1]){src = (seq[1] > seq[0]) ? 1 : 0;}	// newest block wins
	else if(valid[0]){src = 0;}
	else if(valid[1]){src = 1;}
	if(src >= 0){*sequence = seq[src];}
	return src;
}

static void load_registers(const uint32_t *payload){
	for(int i = 0; i < N_INT_REG; i++){__int_reg[i] = (int)payload[i];}
	memcpy(__float_reg, (const void *)&payload[N_INT_REG], N_FLOAT_REG*sizeof(float));
}

void preference_writer_load(PreferenceWriter *pr){
	uint32_t sequence = 0;
	pr->migrate = 0;

	int src = newest_valid(nvm_config, &sequence);
	if(src >= 0){
		load_registers(nvm_config(src) + OFFS_PAYLOAD);
		pr->active_sector = src;
		pr->sequence = sequence;
		pr->loaded = 1;
		return;
	}

	/* Nothing in the config sectors.  Either the chip is new, or this is the
	 * first boot since the bootloader was installed and the config is still
	 * where older firmware put it.  Import it; app_load_config() then saves it to the
	 * config sectors (pr->migrate), before a firmware update can overwrite
	 * the old location. */
	pr->active_sector = 1;		// so the first save targets sector 0
	pr->sequence = 0;

	if(nvm_old_config(0) == NULL){return;}	// this board never ran such firmware: the chip is new

	src = newest_valid(nvm_old_config, &sequence);
	if(src >= 0){
		load_registers(nvm_old_config(src) + OFFS_PAYLOAD);
		pr->sequence = sequence;
		pr->loaded = 1;
		pr->migrate = 1;
		return;
	}

	/* No valid block there either.  Firmware from before the CRC format stored
	 * the raw registers at the base of the first old sector - import those so
	 * calibration survives.  That sector is now the staging slot, so first
	 * rule out firmware: an image (even one the bootloader has invalidated)
	 * starts with a stack pointer, 0x20xxxxxx, where a config has PHASE_ORDER. */
	const uint32_t *legacy = nvm_old_config(0);
	pr->loaded = (legacy[0] != 0xFFFFFFFF) && ((legacy[0] >> 24) != 0x20);
	if(pr->loaded){
		load_registers(legacy);
		pr->migrate = 1;
	}
	/* Otherwise the chip is erased: the boot-time sanitization in
	 * app_load_config() supplies defaults */
}

int preference_writer_save(PreferenceWriter *pr){
	/* Write the RAM config to the sector NOT holding the newest valid block.
	 * The sector erase stalls the whole CPU for up to ~0.5 s - the caller
	 * (save_preferences in fsm.c) kicks the watchdog first and only runs
	 * from the main loop, in states where the gate drive is off. */
	int target = !pr->active_sector;
	uint32_t sequence = pr->sequence + 1;

	block[OFFS_MAGIC] = CONFIG_MAGIC;
	block[OFFS_VERSION] = CONFIG_VERSION;
	block[OFFS_SEQUENCE] = sequence;
	for(int i = 0; i < N_INT_REG; i++){block[OFFS_PAYLOAD + i] = (uint32_t)__int_reg[i];}
	memcpy(&block[OFFS_PAYLOAD + N_INT_REG], __float_reg, N_FLOAT_REG*sizeof(float));
	block[OFFS_CRC] = block_crc(sequence, &block[OFFS_PAYLOAD]);
	if(!nvm_config_write(target, block, OFFS_PAYLOAD + N_PAYLOAD_WORDS)){return 0;}

	/* Verify what actually landed in flash before pointing at it */
	uint32_t check_seq;
	if(!block_valid(nvm_config(target), &check_seq) || (check_seq != sequence)){return 0;}
	pr->active_sector = target;
	pr->sequence = sequence;
	return 1;
}
