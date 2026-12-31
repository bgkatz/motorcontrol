/*
 * platform/gate_driver.h - power stage enable and protection
 */
#ifndef PLATFORM_GATE_DRIVER_H
#define PLATFORM_GATE_DRIVER_H

/* Start-up, in two steps around the zero-current offset measurement:
 * gate_driver_setup wakes and configures the driver and its current sense
 * for the given current limit; gate_driver_setup_finish applies the
 * protection settings and leaves the outputs disabled */
void gate_driver_setup(float i_max);
void gate_driver_setup_finish(void);

/* Outputs on / off.  Called from the control interrupt on state transitions */
void gate_enable(void);
void gate_disable(void);

/* Nonzero once the power stage's own protection has switched the outputs
 * off since gate_enable (a driver fault line, a hardware over-current trip):
 * a code that gate_driver_poll_faults explains on the console.  0 on a board
 * whose protection does not report back.  Called from the control interrupt
 * every cycle while the gate drive is enabled */
int gate_driver_tripped(void);

/* Read and report the driver's fault status.  Called from the main loop
 * about every 100 ms; an implementation that shares a bus with
 * gate_enable/gate_disable must keep the control interrupt out while it
 * uses it, and print only afterwards */
void gate_driver_poll_faults(void);

/* Power stage off using register writes only: safe from any fault handler */
void fault_shutdown(void);

#endif
