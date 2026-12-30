/*
 * platform/nvm.h - non-volatile storage for the config block
 *
 * Two config slots, each erased and written as a whole, so a save never
 * touches the copy it is replacing.  The slots are memory-mapped for reading.
 */
#ifndef PLATFORM_NVM_H
#define PLATFORM_NVM_H

#include <stdint.h>

/* Start of config slot 0 or 1 */
const uint32_t *nvm_config(int slot);

/* Where firmware from before the CAN bootloader kept slot 0 or 1 (read only,
 * imported once), or NULL on a board that never ran such firmware */
const uint32_t *nvm_old_config(int slot);

/* Erase a slot and write n words to it.  1 if the flash reported no error.
 * Stalls the whole CPU, control interrupt included, for the erase time: only
 * from the main loop, with the gate drive off and the watchdog just kicked */
int nvm_config_write(int slot, const uint32_t *words, int n);

/* The CRC of the config block: the STM32 CRC unit's CRC-32 (word-wise, MSB
 * first, polynomial 0x04C11DB7, initial value 0xFFFFFFFF) over `first`
 * followed by n words.  The bootloader computes the same in software */
uint32_t nvm_crc32(uint32_t first, const uint32_t *words, int n);

#endif
