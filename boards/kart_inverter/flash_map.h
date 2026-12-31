/*
 * flash_map.h - where things live in the kart inverter's flash (STM32G473RC,
 * 256 KB as two 128 KB banks: bank 1 at 0x08000000, bank 2 at 0x08040000)
 *
 *   0x08000000   16 KB   CAN bootloader (not written yet: until it is, the
 *                        first 8 bytes hold a stub that starts the application)
 *   0x08004000    4 KB   config slot A
 *   0x08005000    4 KB   config slot B
 *   0x08006000  104 KB   application ("main slot"), to the end of bank 1
 *   0x08040000  104 KB   staging slot for firmware updates
 *   0x0805A000   24 KB   reserved
 *
 * The same names as the F446's bootloader/port/stm32f446/port_map.h, so the
 * update protocol code in control/ is shared.  Once a bootloader is flashed
 * on a board these addresses are fixed for that board.
 */
#ifndef KART_FLASH_MAP_H
#define KART_FLASH_MAP_H

#define BOOT_BL_BASE			0x08000000u
#define BOOT_BL_SIZE			0x00004000u

#define BOOT_CONFIG_A			0x08004000u
#define BOOT_CONFIG_B			0x08005000u
#define BOOT_CONFIG_SIZE		0x00001000u

#define BOOT_MAIN_BASE			0x08006000u
#define BOOT_STAGING_BASE		0x08040000u
#define BOOT_SLOT_SIZE			0x0001A000u

#define BOOT_RAM_BASE			0x20000000u
#define BOOT_RAM_END			0x20018000u		// SRAM1 + SRAM2, 96 KB
#define BOOT_REQ_ADDR			0x20000000u		// 2 words, kept out of the linker script's RAM region

#define BOOT_BOARD_ID			0x47343701u		// 'G47' + board revision 1

#define BOOT_MAX_FRAME			8				// classic CAN frames for now
#define BOOT_MAX_BLOCK			448

#endif
