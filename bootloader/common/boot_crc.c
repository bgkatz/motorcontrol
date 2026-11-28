#include "boot_crc.h"

/* Nibble table: 64 bytes of flash instead of 1 KB, ~2x the bitwise speed */
static const uint32_t crc_nibble[16] = {
	0x00000000, 0x1DB71064, 0x3B6E20C8, 0x26D930AC, 0x76DC4190, 0x6B6B51F4, 0x4DB26158, 0x5005713C,
	0xEDB88320, 0xF00F9344, 0xD6D6A3E8, 0xCB61B38C, 0x9B64C2B0, 0x86D3D2D4, 0xA00AE278, 0xBDBDF21C
};

uint32_t boot_crc32(uint32_t crc, const uint8_t *data, uint32_t len){
	crc = ~crc;
	while(len--){
		crc ^= *data++;
		crc = (crc >> 4) ^ crc_nibble[crc & 0xF];
		crc = (crc >> 4) ^ crc_nibble[crc & 0xF];
	}
	return ~crc;
}

uint32_t boot_crc_stm32(uint32_t crc, uint32_t word){
	crc ^= word;
	for(int i = 0; i < 32; i++){
		crc = (crc & 0x80000000u) ? (crc << 1) ^ 0x04C11DB7u : (crc << 1);
	}
	return crc;
}
