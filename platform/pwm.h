/*
 * platform/pwm.h - three-phase PWM output
 */
#ifndef PLATFORM_PWM_H
#define PLATFORM_PWM_H

/* Start the PWM timer and the current/voltage sampling it triggers.  The
 * outputs stay off until the gate driver is enabled */
void pwm_start(void);

/* High-side duty cycle of terminals U, V, W, 0..1.  Any output inversion is
 * the implementation's business */
void pwm_set_duty(float dtc_u, float dtc_v, float dtc_w);

#endif
