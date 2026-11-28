/*
 * boot_port.h - what each MCU port provides to the shared bootloader code.
 *
 * port_map.h (per port) supplies the memory map:
 *   BOOT_MAIN_BASE / BOOT_STAGING_BASE / BOOT_SLOT_SIZE   the two image slots
 *   BOOT_RAM_BASE / BOOT_RAM_END                          for vector sanity checks
 *   BOOT_REQ_ADDR                                         request word (boot_shared.h)
 *   BOOT_BOARD_ID, BOOT_MAX_FRAME (8 classic, 64 FD)
 *   BOOT_FLASH_PTR(addr)                                  read access to flash
 */
#ifndef BOOT_PORT_H
#define BOOT_PORT_H

#include <stdint.h>
#include "port_map.h"

void port_init(void);			// gate drive off, clocks, millisecond timer, watchdog
void port_can_init(uint8_t node_id);	// accept only BOOT_CAN_OP_CMD frames addressed to node_id
int  port_can_recv(uint8_t *data, uint8_t *len);			// 1 if a frame was read
void port_can_send(const uint8_t *data, uint8_t len);		// blocks briefly; gives up if the bus is dead
uint32_t port_millis(void);
void port_watchdog_kick(void);
void port_led(int on);
void port_get_uid(uint32_t uid[3]);

/* Flash.  Both return 0 on success.  The port may assume the shared code
 * has already range-checked against the slots (boot_flash.c) - these are
 * never called directly from protocol code. */
int  port_flash_erase(uint32_t addr, uint32_t len);		// every erase unit overlapping the range; must kick the watchdog between units
int  port_flash_program(uint32_t addr, const uint8_t *data, uint32_t len);	// addr and len multiples of 8

uint32_t port_req_read(void);		// request word, or 0 if value/complement don't match
void port_req_write(uint32_t value);
void port_reset(void) __attribute__((noreturn));			// lets a pending reply out first
void port_jump(uint32_t base) __attribute__((noreturn));	// start the image at `base`

#endif
