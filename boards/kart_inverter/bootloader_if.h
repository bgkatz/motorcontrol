/*
 * bootloader_if.h
 *
 * The application's view of the firmware update protocol on the kart
 * inverter: the protocol and image header shared with the F446 bootloader,
 * and this board's flash map.  No bootloader has been written for this board
 * yet; the application already sits where one will expect it.
 */
#ifndef INC_BOOTLOADER_IF_H_
#define INC_BOOTLOADER_IF_H_

#include "../../bootloader/common/boot_shared.h"
#include "flash_map.h"

extern const boot_image_header_t image_header;	// this firmware's own header (board_init.c)

#endif /* INC_BOOTLOADER_IF_H_ */
