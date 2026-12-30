/*
 * bootloader_if.h
 *
 * The application's view of the CAN bootloader: the update protocol, the
 * image header, and this board's flash map.  The definitions live with the
 * bootloader (bootloader/); relative includes so no build system needs an
 * extra include path.
 */
#ifndef INC_BOOTLOADER_IF_H_
#define INC_BOOTLOADER_IF_H_

#include "../../bootloader/common/boot_shared.h"
#include "../../bootloader/port/stm32f446/port_map.h"

extern const boot_image_header_t image_header;	// this firmware's own header (main.c)

#endif /* INC_BOOTLOADER_IF_H_ */
