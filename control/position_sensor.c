/*
 * position_sensor.c
 *
 *  Created on: Jul 26, 2020
 *      Author: Ben
 */
#include <stdio.h>
#include <string.h>
#include "position_sensor.h"
#include "math_ops.h"
#include "board.h"
#include "platform/encoder.h"
#include "platform/system.h"
#include "user_config.h"

void ps_warmup(EncoderStruct * encoder, int n){
	/* Hall position sensors noisy on startup.  Take a bunch of samples to clear this data */
	for(int i = 0; i<n; i++){encoder_read();}
}

void ps_sample(EncoderStruct * encoder, float dt){
	/* updates EncoderStruct encoder with the latest sample
	 * after elapsed time dt */

	encoder->old_angle = encoder->angle_singleturn;
	encoder->raw = encoder_read();
	isr_stamp(3);

	/* Linearization */
	int off_1 = encoder->offset_lut[(encoder->raw)>>9];				// lookup table lower entry
	int off_2 = encoder->offset_lut[((encoder->raw>>9)+1)%128];		// lookup table higher entry
	int off_interp = off_1 + ((off_2 - off_1)*(encoder->raw - ((encoder->raw>>9)<<9))>>9);     // Interpolate between lookup table entries
	encoder->count = encoder->raw + off_interp;


	/* Single-turn count relative to the zero position, wrapped to [0, ENC_CPR) */
	int count_wrapped = (encoder->count - M_ZERO) % ENC_CPR;
	if(count_wrapped < 0){count_wrapped += ENC_CPR;}
	encoder->angle_singleturn = TWO_PI_F*((float)count_wrapped)/((float)ENC_CPR);

	encoder->elec_angle = (encoder->ppairs*(float)(encoder->count-E_ZERO))/((float)ENC_CPR);
	int int_angle = (int)encoder->elec_angle;
	encoder->elec_angle = TWO_PI_F*(encoder->elec_angle - (float)int_angle);
	encoder->elec_angle = encoder->elec_angle<0 ? encoder->elec_angle + TWO_PI_F : encoder->elec_angle;	// Add 2*pi to negative numbers

	/* Rollover */
	int rollover = 0;
	float angle_diff = encoder->angle_singleturn - encoder->old_angle;
	if(angle_diff > PI_F){rollover = -1;}
	else if(angle_diff < -PI_F){rollover = 1;}
	encoder->turns += rollover;
	int first_sample = !encoder->first_sample;
	if(first_sample){
		/* On the first sample, pick the turn count so the multi-turn angle starts
		 * within (-3*pi/2, pi/2] of the zero position, like the old mbed firmware.
		 * angle_singleturn is in [0, 2*pi) here, so it can never be negative */
		encoder->turns = 0;
		if(encoder->angle_singleturn > PI_OVER_2_F){encoder->turns = -1;}
		encoder->first_sample = 1;
	}

	/* Multi-turn position, exact in integer counts (good for +/-32768 turns
	 * before overflowing), and in radians for the rest of the firmware */
	int count_multiturn = count_wrapped + ENC_CPR*encoder->turns;
	encoder->angle_multiturn = TWO_PI_F*((float)count_multiturn)/((float)ENC_CPR);

	/* Position history for the velocity, in integer counts so its resolution
	 * doesn't degrade as the float multi-turn angle gets large.  A ring: the
	 * new sample overwrites the oldest, and the slot after it is then the
	 * oldest, N_POS_SAMPLES-1 cycles back */
	encoder->count_head = encoder->count_head + 1 < N_POS_SAMPLES ? encoder->count_head + 1 : 0;
	encoder->count_buff[encoder->count_head] = count_multiturn;
	if(first_sample){	// fill the buffer on the first sample so velocity starts at zero, not with a spike
		for(int i = 0; i<N_POS_SAMPLES; i++){encoder->count_buff[i] = count_multiturn;}
	}

	/* Velocity: finite difference of the integer counts.  Differencing counts
	 * instead of the float angles keeps velocity resolution independent of how
	 * far the multi-turn position is from zero */
	/* (Tried a moving least-squares fit here; it wasn't any better than the simple difference) */
	encoder->velocity = TWO_PI_F*((float)(count_multiturn - PS_OLDEST(encoder)))
			/((float)ENC_CPR*dt*(float)(N_POS_SAMPLES-1));
	encoder->elec_velocity = encoder->ppairs*encoder->velocity;

#ifdef ENC_AGE
	/* A board whose reading is ENC_AGE seconds old when the currents are
	 * sampled (a slow link read ahead of time, a sensor with latency): the
	 * rotor has moved on by speed * age since.  Only the electrical angle is
	 * corrected - it is what the current loop turns on */
	encoder->elec_angle += ENC_AGE*encoder->elec_velocity;
	if(encoder->elec_angle >= TWO_PI_F){encoder->elec_angle -= TWO_PI_F;}
	else if(encoder->elec_angle < 0.0f){encoder->elec_angle += TWO_PI_F;}
#endif
}

void ps_print(EncoderStruct * encoder, int dt_ms){
	printf("Raw: %d", encoder->raw);
	printf("   Linearized Count: %d", encoder->count);
	printf("   Single Turn: %f", encoder->angle_singleturn);
	printf("   Multiturn: %f", encoder->angle_multiturn);
	printf("   Electrical: %f", encoder->elec_angle);
	printf("   Turns:  %d\r\n", encoder->turns);
	//HAL_Delay(dt_ms);
}
