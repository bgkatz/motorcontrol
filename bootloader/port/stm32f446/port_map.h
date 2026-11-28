/*
 * port_map.h - memory map for the STM32F446RE motor controller
 * (https://github.com/bgkatz/3phase_integrated)
 *
 * Shared by the bootloader, the application (via Core/Inc/bootloader_if.h)
 * and the PC simulation.  These addresses are baked into the bootloader:
 * changing them means re-flashing it over ST-Link.
 *
 *   sector  address      size    use
 *   0-1     0x08000000   32 KB   bootloader
 *   2       0x08008000   16 KB   config A  } ping-pong pair,
 *   3       0x0800C000   16 KB   config B  } written only by the application
 *   4       0x08010000   64 KB   reserved (future table storage)
 *   5       0x08020000  128 KB   main slot - the application runs here
 *   6       0x08040000  128 KB   staging slot - downloads land here
 *   7       0x08060000  128 KB   reserved (future table storage)
 */
#ifndef PORT_MAP_H
#define PORT_MAP_H

#define BOOT_BL_BASE			0x08000000u
#define BOOT_BL_SIZE			0x00008000u

#define BOOT_CONFIG_A			0x08008000u
#define BOOT_CONFIG_B			0x0800C000u
/* Where the config lived before the bootloader existed.  Read-only now:
 * the application imports from here once, and the bootloader looks here
 * for its node ID on a board that hasn't been migrated yet.  OLD_A is the
 * staging slot, so anything read from it must be checked for not being
 * firmware. */
#define BOOT_CONFIG_OLD_A		0x08040000u
#define BOOT_CONFIG_OLD_B		0x08060000u

#define BOOT_MAIN_BASE			0x08020000u
#define BOOT_STAGING_BASE		0x08040000u
#define BOOT_SLOT_SIZE			0x00020000u

#define BOOT_RAM_BASE			0x20000000u
#define BOOT_RAM_END			0x20020000u
#define BOOT_REQ_ADDR			0x20000000u		// 2 words, excluded from both linker scripts' RAM region

#define BOOT_BOARD_ID			0x46343401u		// 'F44' + board revision 1.  Must match BOARD_ID in hw_config.h

#define BOOT_MAX_FRAME			8				// classic CAN
#define BOOT_MAX_BLOCK			448				// bytes per block: 64 classic data frames, multiple of 8

#ifdef BOOT_SIM
extern uint8_t sim_flash[];
#define BOOT_FLASH_PTR(addr)	((const uint8_t *)&sim_flash[(addr) - BOOT_BL_BASE])
#else
#define BOOT_FLASH_PTR(addr)	((const uint8_t *)(addr))
#endif

#endif
