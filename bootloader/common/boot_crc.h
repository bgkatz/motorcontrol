#ifndef BOOT_CRC_H
#define BOOT_CRC_H
#include <stdint.h>

/* CRC-32 as in zlib/Ethernet (reflected 0xEDB88320, init and final XOR
 * 0xFFFFFFFF).  Start with crc = 0; calls chain. */
uint32_t boot_crc32(uint32_t crc, const uint8_t *data, uint32_t len);

/* The STM32 hardware CRC unit's algorithm in software (0x04C11DB7, MSB
 * first, word at a time, init 0xFFFFFFFF, no final XOR) - what the
 * application's preference_writer uses for config blocks.  Start with
 * crc = 0xFFFFFFFF. */
uint32_t boot_crc_stm32(uint32_t crc, uint32_t word);

#endif
