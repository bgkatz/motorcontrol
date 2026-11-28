/* CAN bootloader entry point, STM32F446 */
#include "boot_core.h"

/* Same header format as an application image, at the same offset, so the
 * application can report the bootloader's version over CAN */
const boot_image_header_t bootloader_header __attribute__((section(".image_header"), used)) = {
	.magic = BOOT_HDR_MAGIC,
	.size = BOOT_HDR_UNSTAMPED,
	.crc = BOOT_HDR_UNSTAMPED,
	.board_id = BOOT_BOARD_ID,
	.version = {.u = BOOT_VERSION},
	.reserved = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu},
};

int main(void){
	boot_early();						// jumps to the application if the previous pass said so
	port_init();
	boot.node_id = boot_config_node_id();
	port_can_init(boot.node_id);
	boot_startup();
	for(;;){boot_poll();}
}
