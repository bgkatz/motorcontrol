/*
 * boot_shared.h
 *
 * Everything the bootloader, the application and the host tool agree on:
 * the CAN update protocol, the image header, and the RAM word used to pass
 * a request across a reset.  MCU-independent - no addresses in here; those
 * live in each port's port_map.h.
 *
 * The protocol description of record is docs/can_bootloader.md.
 */
#ifndef BOOT_SHARED_H
#define BOOT_SHARED_H

#include <stdint.h>

/* ---- CAN IDs: same (opcode << 7) | node_id scheme as the control protocol ---- */
#define BOOT_CAN_OP_CMD			0xD		// host -> node
#define BOOT_CAN_OP_REPLY		0xE		// node -> host

#define BOOT_PROTO_VERSION		1

/* ---- Commands (byte 0 of a BOOT_CAN_OP_CMD frame) ----
 * Every command is answered with [cmd, status, ...] and is safe to repeat.
 * Multi-byte fields are little-endian. */
#define BOOT_CMD_GET_INFO		0x01	// [cmd, index]            -> [cmd, st, index, u32 value, u8 extra]
#define BOOT_CMD_ENTER			0x02	// [cmd, key u32]          -> [cmd, st]
#define BOOT_CMD_ERASE			0x03	// [cmd, image_len u32]    -> [cmd, st]            (slow: sector erase)
#define BOOT_CMD_BLOCK_BEGIN	0x04	// [cmd, offset u32, len u16] -> [cmd, st]
#define BOOT_CMD_BLOCK_END		0x05	// [cmd, crc32 u32]        -> [cmd, st, next_offset u32]
#define BOOT_CMD_FINALIZE		0x06	// [cmd]                   -> [cmd, st, image crc u32]
#define BOOT_CMD_BOOT			0x07	// [cmd, key u32]          -> [cmd, st], then the node resets
#define BOOT_CMD_DATA			0x80	// [0x80 | seq, payload...]   no reply.  seq counts from 0 in each block

#define BOOT_KEY				0xB007C0DEu		// guards ENTER and BOOT against stray frames

/* GET_INFO indices.  Unknown indices answer BOOT_ST_BAD_ARG */
#define BOOT_INFO_MODE			0		// value: [proto version][max frame payload][max block, u16].  extra: BOOT_MODE_x
#define BOOT_INFO_BOARD			1		// value: board ID.  extra: BOOT_FLAG_x bits
#define BOOT_INFO_SLOT_SIZE		2		// value: largest image that fits
#define BOOT_INFO_APP_VERSION	3		// value: version word from the installed image's header
#define BOOT_INFO_APP_CRC		4		// value: CRC from the installed image's header
#define BOOT_INFO_APP_SIZE		5		// value: size from the installed image's header
#define BOOT_INFO_UID0			6		// value: chip unique ID, 3 words
#define BOOT_INFO_UID1			7
#define BOOT_INFO_UID2			8
#define BOOT_INFO_BL_VERSION	9		// value: bootloader version word (0 if no bootloader is installed)

#define BOOT_MODE_APP			0		// the application answered
#define BOOT_MODE_WINDOW		1		// bootloader, in the power-up listen window: only GET_INFO and ENTER work
#define BOOT_MODE_UPDATE		2		// bootloader, update mode

#define BOOT_FLAG_MAIN_VALID	0x01	// the installed image is bootable
#define BOOT_FLAG_MAIN_STAMPED	0x02	// ...and carries a CRC (not a debugger-flashed image)
#define BOOT_FLAG_STAGED		0x04	// a verified image is waiting to be installed on the next reset

/* Status codes */
#define BOOT_ST_OK				0
#define BOOT_ST_BAD_CMD			1		// unknown command or wrong frame length
#define BOOT_ST_BAD_ARG			2		// offset/length out of range
#define BOOT_ST_WRONG_STATE		3		// app: not in menu mode.  bootloader: ENTER or ERASE needed first
#define BOOT_ST_BAD_KEY			4
#define BOOT_ST_BLOCK			5		// data frames lost, duplicated out of order, or the wrong byte count
#define BOOT_ST_CRC				6		// block or image CRC mismatch
#define BOOT_ST_FLASH			7		// erase/program failed or read-back mismatch
#define BOOT_ST_NOT_ERASED		8		// target isn't blank and doesn't already hold this data: ERASE again
#define BOOT_ST_NO_IMAGE		9		// nothing bootable
#define BOOT_ST_WRONG_BOARD		10		// image is for different hardware
#define BOOT_ST_BAD_IMAGE		11		// header missing, bad size, or vectors don't point into the slot

/* ---- Image header ----
 * Lives at BOOT_HDR_OFFSET from the start of every image (the offset clears
 * the vector table on F4 and G4).  The build stamps `size` and `crc`
 * (tools/fw_image.py); an image straight out of the linker still has them
 * at 0xFFFFFFFF ("unstamped"), which the bootloader runs without a CRC
 * check so debugger flashing keeps working.  Unstamped images can't be
 * sent over CAN. */
#define BOOT_HDR_OFFSET			0x200
#define BOOT_HDR_MAGIC			0x4D434657u		// 'MCFW'
#define BOOT_HDR_UNSTAMPED		0xFFFFFFFFu

typedef struct{
	uint32_t magic;			// BOOT_HDR_MAGIC
	uint32_t size;			// image length in bytes from the start of the slot, multiple of 8
	uint32_t crc;			// CRC-32 (zlib) of the image, skipping this word
	uint32_t board_id;		// hardware the image is built for
	union{uint32_t u; float f;} version;	// opaque to the bootloader
	uint32_t reserved[3];
}boot_image_header_t;

#define BOOT_HDR_CRC_OFFSET		(BOOT_HDR_OFFSET + 8)

/* ---- Request word, passed across a reset ----
 * Two words at a fixed RAM address that both linker scripts keep out of
 * .data/.bss: the value and its complement.  Anything else (including
 * power-on garbage) means "no request". */
#define BOOT_REQ_STAY			0x57A7B007u		// app -> bootloader: go to update mode
#define BOOT_REQ_RUN_APP		0xA99B007Eu		// bootloader -> itself: jump to the app straight out of reset

#endif
