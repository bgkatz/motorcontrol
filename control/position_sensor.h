/*
 * position_sensor.h
 *
 *  Created on: Jul 26, 2020
 *      Author: Ben
 */

#ifndef INC_POSITION_SENSOR_H_
#define INC_POSITION_SENSOR_H_


#include <stdint.h>

#include "board.h"

/* Velocity is the position difference across a fixed time window, so its
 * resolution and lag do not depend on the loop rate: 19 cycles at 40 kHz.
 * The window is a whole number of cycles, at least one */
#define VEL_WINDOW		.000475f
#define N_POS_MAX		64				// room for the window at loop rates up to 130 kHz
#define VEL_CYCLES		((int)(VEL_WINDOW/DT + 0.5f))
#define N_POS_SAMPLES	((VEL_CYCLES < 1 ? 1 : (VEL_CYCLES > N_POS_MAX-1 ? N_POS_MAX-1 : VEL_CYCLES)) + 1)	// position samples the window spans
#define N_LUT 128

typedef struct{
	float angle_singleturn, old_angle, angle_multiturn, elec_angle, velocity, elec_velocity, ppairs;
	int raw, count, turns;
	int count_buff[N_POS_MAX];		// multi-turn position history in integer counts, for the velocity calculation: a ring of N_POS_SAMPLES
	int count_head;					// where the newest sample is; the next slot round holds the oldest
	int m_zero, e_zero;
	int offset_lut[N_LUT];
	uint8_t first_sample;
} EncoderStruct;

/* The oldest position in the velocity window (N_POS_SAMPLES-1 cycles back) */
#define PS_OLDEST(enc)	((enc)->count_buff[(enc)->count_head + 1 < N_POS_SAMPLES ? (enc)->count_head + 1 : 0])


void ps_warmup(EncoderStruct * encoder, int n);
void ps_sample(EncoderStruct * encoder, float dt);
void ps_print(EncoderStruct * encoder, int dt_ms);

#endif /* INC_POSITION_SENSOR_H_ */
