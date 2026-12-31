/*
 * app.h
 *
 * The application as the board sees it.  A board's main() brings up its
 * clocks and peripherals, then:
 *
 *     app_load_config();
 *     app_start();
 *     for(;;){ delay_ms(1); app_slow_loop(); }
 *
 * and calls control_isr() from its PWM-synchronized interrupt.
 */
#ifndef APP_H
#define APP_H

void app_load_config(void);		// stored settings into RAM, defaults on an erased chip
void app_start(void);			// set up the controller, the power stage and CAN; start the control interrupt
void app_slow_loop(void);		// main loop work, about once a millisecond: printing, flash writes, fault polling
void control_isr(void);			// one control period: sample, check faults, run the state machine, service CAN

#endif
