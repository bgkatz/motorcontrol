/*
 * platform/system.h - watchdog, reset, time, the control interrupt, odds and ends
 */
#ifndef PLATFORM_SYSTEM_H
#define PLATFORM_SYSTEM_H

#include <stdint.h>

/* The watchdog resets the chip if the control interrupt stops running */
void watchdog_kick(void);

/* 1 if the last reset was the watchdog's.  Clears the reset flags */
int system_reset_was_watchdog(void);

/* Blocking delay.  Main loop only; the control interrupt keeps running */
void delay_ms(uint32_t ms);

/* Start serial reception and the control interrupt: from here on
 * control_isr() (control/app.c) runs once per PWM period */
void system_start(void);

/* Power stage off, then restart into the CAN bootloader and stay there for
 * a firmware update.  Does not return on the target */
void system_enter_bootloader(void);

/* What the firmware update protocol reports about this chip and its
 * bootloader: unique ID word 0-2, and the bootloader's version word (0 if
 * none is installed) */
uint32_t system_uid(int word);
uint32_t system_bootloader_version(void);

void led_set(int on);

/* Bench diagnostic (make EXTRA_DEFS=-DISR_TIMING): records the time since
 * the control interrupt started as stage n's time.  Nothing otherwise */
#ifdef ISR_TIMING
void isr_stamp(int stage);
#else
#define isr_stamp(stage) ((void)0)
#endif

#endif
