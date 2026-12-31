/*
 * platform/adc.h - phase current and bus voltage sampling
 */
#ifndef PLATFORM_ADC_H
#define PLATFORM_ADC_H

typedef struct{
	int i_u, i_v;		// phase current sense on terminals U and V, raw counts
	int v_bus;			// bus voltage, raw counts
} AdcSample;

/* The conversions triggered by the current PWM period, sampled at the same
 * point of every period.  Called once per control interrupt; waits for the
 * conversion if it has not finished */
void adc_sample(AdcSample *sample);

/* Amps per count of the current sense, for a drive set up for this current
 * limit (the sense gain may depend on it).  Volts per count is V_SCALE in
 * board.h */
float adc_current_scale(float i_max);

#endif
