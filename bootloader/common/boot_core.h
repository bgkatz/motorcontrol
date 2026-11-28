/* boot_core.h - shared bootloader internals */
#ifndef BOOT_CORE_H
#define BOOT_CORE_H

#include <stdint.h>
#include "boot_shared.h"
#include "boot_port.h"

#define BOOT_VERSION			0x00010000u		// 1.0
#define BOOT_WINDOW_MS			100				// power-up listen window
#define BOOT_IDLE_MS			30000			// leave update mode after this long with no commands (if there's an app to run)

typedef struct{
	uint8_t node_id;
	uint8_t mode;				// BOOT_MODE_WINDOW or BOOT_MODE_UPDATE
	uint8_t main_ok;			// main slot is bootable
	uint8_t main_stamped;		// ...and CRC-checked
	uint8_t staged_ok;			// staging slot passed FINALIZE
	uint32_t t_start;
	uint32_t t_last_cmd;
	uint32_t erased_len;		// bytes of the staging slot erased in this session
	struct{
		uint8_t active, error, seq;
		uint32_t offset, len, rx;
		uint8_t buf[BOOT_MAX_BLOCK];
	}blk;
}boot_state_t;

extern boot_state_t boot;

/* boot_core.c */
void boot_early(void);			// first thing after reset: take the fast path into the app if asked to
void boot_startup(void);		// after port_init: install a staged image, decide between window and update mode
void boot_poll(void);			// main loop body
uint8_t boot_image_check(uint32_t base, int *stamped);		// BOOT_ST_x
const boot_image_header_t *boot_image_header(uint32_t base);
int  boot_is_blank(uint32_t addr, uint32_t len);
int  boot_flash_erase(uint32_t addr, uint32_t len);			// 0 = ok.  Refuses anything outside the two slots
int  boot_flash_program(uint32_t addr, const uint8_t *data, uint32_t len);

/* boot_config.c */
uint8_t boot_config_node_id(void);

/* boot_proto.c */
void boot_proto_handle(const uint8_t *data, uint8_t len);

#endif
