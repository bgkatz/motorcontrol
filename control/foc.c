/*
 * foc.c
 *
 *  Created on: Aug 2, 2020
 *      Author: ben
 */

#include "foc.h"
#include "position_sensor.h"
#include "math_ops.h"
#include "board.h"
#include "tuning.h"
#include "dq_table.h"
#include "user_config.h"
#include "platform/pwm.h"
#include "platform/adc.h"
#include "platform/gate_driver.h"

void set_dtc(ControllerStruct *controller){
	/* Handle phase order swapping so that voltage/current/torque match encoder direction */
	if(!PHASE_ORDER){pwm_set_duty(controller->dtc_u, controller->dtc_v, controller->dtc_w);}
	else{pwm_set_duty(controller->dtc_v, controller->dtc_u, controller->dtc_w);}
}

void analog_sample (ControllerStruct *controller){
	/* Phase current and bus voltage conversions are triggered by the PWM
	 * timer, so they are sampled at the same point in the PWM cycle every
	 * loop - the same event that runs the control interrupt */
	AdcSample sample;
	adc_sample(&sample);

	/* Handle phase order swapping so that voltage/current/torque match encoder direction */
	if(!PHASE_ORDER){
		controller->adc_a_raw = sample.i_u;
		controller->adc_b_raw = sample.i_v;
	}
	else{
		controller->adc_a_raw = sample.i_v;
		controller->adc_b_raw = sample.i_u;
	}
	controller->adc_vbus_raw = sample.v_bus;
	controller->v_bus = (float)controller->adc_vbus_raw*V_SCALE;
	/* Filtered here rather than in commutate() so it tracks in every state.
	 * It used to be updated only while commutating, which left it stuck at its
	 * power-on value of zero whenever the gate drive was off - so CAN telemetry
	 * and the legacy packed reply both reported 0 V outside motor mode, and
	 * v_max started from zero on entry to motor mode until the filter caught
	 * up.  Same filter, same update rate while commutating: no change to
	 * control behaviour, but the value is now always valid */
	controller->v_bus_filt = (1.0f-VBUS_FILT_ALPHA)*controller->v_bus_filt + VBUS_FILT_ALPHA*controller->v_bus;

    controller->i_a = controller->i_scale*(float)(controller->adc_a_raw - controller->adc_a_offset);    // Calculate phase currents from ADC readings
    controller->i_b = controller->i_scale*(float)(controller->adc_b_raw - controller->adc_b_offset);
    controller->i_c = -controller->i_a - controller->i_b;

}

void abc( float theta, float d, float q, float *a, float *b, float *c){
    /* Inverse DQ0 Transform
    Phase current amplitude = lengh of dq vector
    i.e. iq = 1, id = 0, peak phase current of 1 */

    float sf, cf;
    sincos_lut(theta, &sf, &cf);

    *a = cf*d - sf*q;
    *b = (SQRT3_2*sf-.5f*cf)*d - (-SQRT3_2*cf-.5f*sf)*q;
    *c = (-SQRT3_2*sf-.5f*cf)*d - (SQRT3_2*cf-.5f*sf)*q;
    }


void dq0(float theta, float a, float b, float c, float *d, float *q){
    /* DQ0 Transform
    Phase current amplitude = lengh of dq vector
    i.e. iq = 1, id = 0, peak phase current of 1*/

    float sf, cf;
    sincos_lut(theta, &sf, &cf);

    *d = 0.6666667f*(cf*a + (SQRT3_2*sf-.5f*cf)*b + (-SQRT3_2*sf-.5f*cf)*c);   ///Faster DQ0 Transform
    *q = 0.6666667f*(-sf*a - (-SQRT3_2*cf-.5f*sf)*b - (SQRT3_2*cf-.5f*sf)*c);

    }

void svm(float v_max, float u, float v, float w, float *dtc_u, float *dtc_v, float *dtc_w){
    /* Space Vector Modulation.  u, v, w are phase voltages in volts; v_max is
     the largest phase amplitude, v_bus*(DTC_MAX-DTC_MIN)/sqrt(3), at which
     the duty cycles span DTC_MIN..DTC_MAX.

     With the min/max offset removed, a phase amplitude V peaks at V*sqrt(3)/2,
     so that span needs scale = (DTC_MAX-DTC_MIN)/(sqrt(3)*v_max), which is
     1/v_bus: a duty difference times the bus voltage is then the line-to-line
     voltage asked for.  (Until 2026-12 the scale was 0.5/v_max: the voltage
     applied was 0.92 of the command and the duty cycles stopped at 0.037 and
     0.903.) */

    float v_offset = (fminf3(u, v, w) + fmaxf3(u, v, w))*0.5f;
    float v_midpoint = .5f*(DTC_MAX+DTC_MIN);
    float scale = v_max > 0.0f ? SQRT1_3*(DTC_MAX-DTC_MIN)*OVERMODULATION/v_max : 0.0f;	// no drive voltage until the bus voltage measurement is valid

    *dtc_u = fast_fminf(fast_fmaxf(((u - v_offset)*scale + v_midpoint ), DTC_MIN), DTC_MAX);
    *dtc_v = fast_fminf(fast_fmaxf(((v - v_offset)*scale + v_midpoint ), DTC_MIN), DTC_MAX);
    *dtc_w = fast_fminf(fast_fmaxf(((w - v_offset)*scale + v_midpoint ), DTC_MIN), DTC_MAX);

    }

void zero_current(ControllerStruct *controller){
	/* Measure zero-current ADC offset */

    int adc_a_offset = 0;
    int adc_b_offset = 0;
    int n = 1000;
    controller->dtc_u = 0.f;
    controller->dtc_v = 0.f;
    controller->dtc_w = 0.f;
    set_dtc(controller);

    for (int i = 0; i<n; i++){               // Average n samples
    	analog_sample(controller);
    	adc_a_offset +=  controller->adc_a_raw;
    	adc_b_offset += controller->adc_b_raw;
     }
    controller->adc_a_offset = adc_a_offset/n;
    controller->adc_b_offset = adc_b_offset/n;

    }

void init_controller_params(ControllerStruct *controller){

	/* Current loop gains.  With the motor's phase resistance and inductances
	 * in the config, the proportional gain is the one that gives a bandwidth
	 * of I_BW (k = 2*pi*I_BW*L, volts per amp) and the integrator cancels the
	 * motor's electrical pole (ki = R/L per second).  Without them, the
	 * defaults in tuning.h, which is every board configured before these
	 * settings existed */
	if((R_PHASE > 0.0f) && (L_D > 0.0f) && (L_Q > 0.0f)){
		controller->k_d = TWO_PI_F*I_BW*L_D;
		controller->k_q = TWO_PI_F*I_BW*L_Q;
		controller->ki_d = fast_fminf((R_PHASE/L_D)*DT, 1.0f);
		controller->ki_q = fast_fminf((R_PHASE/L_Q)*DT, 1.0f);
	}
	else{
		controller->ki_d = KI_D;
		controller->ki_q = KI_Q;
		controller->k_d = K_SCALE*I_BW;
		controller->k_q = K_SCALE*I_BW;
	}
    controller->ki_fw = .1f*KI_D;
    /* The d/q table is used when this build has one, the config turns it on,
     * and it was made for a current this board is set up to allow */
    controller->dq_table_on = dq_table_present() && (DQ_TABLE_EN == 1) && (dq_table_i_max() <= I_MAX);
    controller->flux_linkage = KT/(1.5f*PPAIRS);
    controller->i_scale = adc_current_scale(I_MAX);
    controller->fault = 0;
    /* Gross overcurrent latch threshold.  Note that at 40X CSA gain the sense
     * range (~41 A) can clip below 1.5*I_MAX - measurement saturation then
     * masks this fault, and the DRV8323 VDS OCP is the protection for shorts */
    controller->i_oc_limit = 1.5f*I_MAX;

    }

void reset_foc(ControllerStruct *controller){

	pwm_set_duty(0.5f, 0.5f, 0.5f);
    controller->i_d_des = 0;
    controller->i_q_des = 0;
    controller->i_d = 0;
    controller->i_q = 0;
    controller->i_q_filt = 0;
    controller->q_int = 0;
    controller->d_int = 0;
    controller->v_q = 0;
    controller->v_d = 0;
    controller->fw_int = 0;
    controller->dq_w_valid = 0;
    controller->otw_flag = 0;

    }

void reset_observer(ObserverStruct *observer){
/*
    observer->temperature = 25.0f;
    observer->temp_measured = 25.0f;
    //observer->resistance = .1f;
*/
}

void update_observer(ControllerStruct *controller, ObserverStruct *observer)
{
	/*
    /// Update observer estimates ///
    // Resistance observer //
    // Temperature Observer //
    observer->delta_t = (float)observer->temperature - T_AMBIENT;
    float i_sq = controller->i_d*controller->i_d + controller->i_q*controller->i_q;
    observer->q_in = (R_NOMINAL*1.5f)*(1.0f + .00393f*observer->delta_t)*i_sq;
    observer->q_out = observer->delta_t*R_TH;
    observer->temperature += (INV_M_TH*DT)*(observer->q_in-observer->q_out);

    //float r_d = (controller->v_d*(DTC_MAX-DTC_MIN) + SQRT3*controller->dtheta_elec*(L_Q*controller->i_q))/(controller->i_d*SQRT3);
    float r_q = (controller->v_q*(DTC_MAX-DTC_MIN) - SQRT3*controller->dtheta_elec*(L_D*controller->i_d + WB))/(controller->i_q*SQRT3);
    observer->resistance = r_q;//(r_d*controller->i_d + r_q*controller->i_q)/(controller->i_d + controller->i_q); // voltages more accurate at higher duty cycles

    //observer->resistance = controller->v_q/controller->i_q;
    if(isnan(observer->resistance) || isinf(observer->resistance)){observer->resistance = R_NOMINAL;}
    float t_raw = ((T_AMBIENT + ((observer->resistance/R_NOMINAL) - 1.0f)*254.5f));
    if(t_raw > 200.0f){t_raw = 200.0f;}
    else if(t_raw < 0.0f){t_raw = 0.0f;}
    observer->temp_measured = .999f*observer->temp_measured + .001f*t_raw;
    float e = (float)observer->temperature - observer->temp_measured;
    observer->trust = (1.0f - .004f*fminf(abs(controller->dtheta_elec), 250.0f)) * (.01f*(fminf(i_sq, 100.0f)));
    observer->temperature -= observer->trust*.0001f*e;
    //printf("%.3f\n\r", e);

    if(observer->temperature > TEMP_MAX){controller->otw_flag = 1;}
    else{controller->otw_flag = 0;}
    */
}

void field_weaken(ControllerStruct *controller)
{
       /// Field Weakening ///

       controller->fw_int += controller->ki_fw*(controller->v_max - 1.0f - controller->v_ref);
       controller->fw_int = fast_fmaxf(fast_fminf(controller->fw_int, 0.0f), -fast_fminf(I_FW_MAX, controller->i_max));
       /* Reduce the q current reference magnitude as field weakening increases, saturating at zero */
       if(controller->i_q_des > 0.0f){controller->i_q_des = fast_fmaxf(controller->i_q_des + controller->fw_int, 0.0f);}
       else{controller->i_q_des = fast_fminf(controller->i_q_des - controller->fw_int, 0.0f);}
       controller->i_d_des = controller->fw_int;
       float q_max_squared = controller->i_max*controller->i_max - controller->i_d_des*controller->i_d_des;
       float q_max = q_max_squared > 0.0f ? sqrtf(q_max_squared) : 0.0f;
       controller->i_q_des = fast_fmaxf(fast_fminf(controller->i_q_des, q_max), -q_max);


}
void commutate(ControllerStruct *controller, EncoderStruct *encoder)
{
	/* Do Field Oriented Control */

		controller->theta_elec = encoder->elec_angle;
		controller->dtheta_elec = encoder->elec_velocity;
		controller->dtheta_mech = encoder->velocity/GR;
		controller->theta_mech = encoder->angle_multiturn/GR;

       /// Commutation  ///
       dq0(controller->theta_elec, controller->i_a, controller->i_b, controller->i_c, &controller->i_d, &controller->i_q);    //dq0 transform on currents - 3.8 us

       controller->i_q_filt = (1.0f-CURRENT_FILT_ALPHA)*controller->i_q_filt + CURRENT_FILT_ALPHA*controller->i_q;	// these aren't used for control but are sometimes nice for debugging
       controller->i_d_filt = (1.0f-CURRENT_FILT_ALPHA)*controller->i_d_filt + CURRENT_FILT_ALPHA*controller->i_d;
       /* v_bus_filt is maintained by analog_sample(), which runs every cycle in
        * every state - see the note there */

       controller->v_max = OVERMODULATION*controller->v_bus_filt*(DTC_MAX-DTC_MIN)*SQRT1_3;
       controller->i_max = I_MAX; //I_MAX*(!controller->otw_flag) + I_MAX_CONT*controller->otw_flag;

       limit_norm(&controller->i_d_des, &controller->i_q_des, controller->i_max);	// 2.3 us

       /// PI Controller ///
       float i_d_error = controller->i_d_des - controller->i_d;
       float i_q_error = controller->i_q_des - controller->i_q;

       // Calculate decoupling feed-forward voltages //

       float v_d_ff = 0.0f;//-SQRT3*controller->dtheta_elec*L_Q*controller->i_q;
       float v_q_ff = 0.0f;//SQRT3*controller->dtheta_elec*(0.0f*L_D*controller->i_d + controller->flux_linkage);

       controller->v_d = controller->k_d*i_d_error + controller->d_int + v_d_ff;

       controller->v_d = fast_fmaxf(fast_fminf(controller->v_d, controller->v_max), -controller->v_max);

       controller->d_int += controller->k_d*controller->ki_d*i_d_error;
       controller->d_int = fast_fmaxf(fast_fminf(controller->d_int, controller->v_max), -controller->v_max);
       float vq_max = controller->v_max;//sqrtf(controller->v_max*controller->v_max - controller->v_d*controller->v_d);

       controller->v_q = controller->k_q*i_q_error + controller->q_int + v_q_ff;
       controller->q_int += controller->k_q*controller->ki_q*i_q_error;
       controller->q_int = fast_fmaxf(fast_fminf(controller->q_int, controller->v_max), -controller->v_max);
       controller->v_ref = sqrtf(controller->v_d*controller->v_d + controller->v_q*controller->v_q);
       controller->v_q = fast_fmaxf(fast_fminf(controller->v_q, vq_max), -vq_max);

       limit_norm(&controller->v_d, &controller->v_q, controller->v_max);

       abc(controller->theta_elec + 1.5f*DT*controller->dtheta_elec, controller->v_d, controller->v_q, &controller->v_u, &controller->v_v, &controller->v_w); //inverse dq0 transform on voltages
       svm(controller->v_max, controller->v_u, controller->v_v, controller->v_w, &controller->dtc_u, &controller->dtc_v, &controller->dtc_w); //space vector modulation

       set_dtc(controller);

    }


void current_reference(ControllerStruct *controller, EncoderStruct *encoder){
	/* Turns the torque demand into the d/q current references.  On entry
	 * torque_control has set i_q_des from the torque law (clamped, and zeroed
	 * above V_BUS_MAX) and i_d_des = 0.
	 *
	 * Without a table: i_q is the torque over KT, a throttle command is that
	 * fraction of the current limit, and the field-weakening integrator adds
	 * negative i_d at the voltage limit.
	 *
	 * With the d/q table: the table gives i_d and i_q for a fraction of the
	 * torque available at this speed and bus voltage, and holds the voltage
	 * limit itself, so the integrator is not used */
	float over_voltage = controller->v_bus > V_BUS_MAX;
	if(!controller->dq_table_on){
		if(controller->throttle_mode){
			controller->i_q_des = over_voltage ? 0.0f : controller->throttle*controller->i_max;
		}
		controller->t_cmd = controller->i_q_des*KT*GR;
		controller->t_avail = (controller->i_q_des < 0.0f ? -controller->i_max : controller->i_max)*KT*GR;
		field_weaken(controller);
		return;
	}

	/* The table is for speed >= 0 with positive = motoring.  Turning the
	 * other way is the mirror image: flip the command going in and i_q
	 * coming out */
	DqTableOut out;
	/* Motor speed, mechanical rad/s, filtered: the table turns speed into a
	 * flux limit, so noise on the speed reading (a few percent at speed)
	 * comes straight out as noise on the i_d reference at the voltage limit */
	if(!controller->dq_w_valid){
		controller->dq_w = encoder->velocity;
		controller->dq_w_valid = 1;
	}
	controller->dq_w += DQ_SPEED_FILT_ALPHA*(encoder->velocity - controller->dq_w);
	float w = controller->dq_w;
	float dir = w < 0.0f ? -1.0f : 1.0f;
	float speed = w*dir;
	float r = R_PHASE > 0.0f ? R_PHASE : dq_table_r_phase();
	/* The modulator's limit is commutate's v_max; the table gets a little
	 * less, to leave the current loop room */
	float v_phase_max = DQ_TABLE_V_MARGIN*OVERMODULATION*controller->v_bus_filt*(DTC_MAX-DTC_MIN)*SQRT1_3;
	float pct;
	if(controller->throttle_mode){
		pct = controller->throttle*dir;
	}
	else{
		/* A torque demand becomes a fraction of the envelope.  The envelope
		 * is what the last cycle's lookup returned for that side: it moves
		 * only with speed and bus voltage, and the lookup clamps the
		 * fraction, so the limit holds regardless.  With no envelope for
		 * the side yet (the demand changed between motoring and
		 * regeneration, or nothing is available) this cycle asks for no
		 * torque on that side, which returns its envelope for the next:
		 * one lookup per cycle, always */
		float torque = controller->i_q_des*KT*dir;				// motor side, positive = motoring
		float side = torque < 0.0f ? -1.0f : 1.0f;
		if((side != controller->dq_side) || !(controller->dq_env > 0.0f)){
			pct = side*DQ_PCT_ZERO;
		}
		else{
			pct = torque/controller->dq_env;
			pct = fast_fmaxf(fast_fminf(pct, 1.0f), -1.0f);
		}
	}
	if(over_voltage){pct = (pct < 0.0f ? -DQ_PCT_ZERO : DQ_PCT_ZERO);}								// no torque, but keep the field weakening the speed needs
	dq_table_lookup(v_phase_max, speed, pct, r, &out);
	controller->dq_env = fabsf(out.torque_envelope);
	controller->dq_side = pct < 0.0f ? -1.0f : 1.0f;
	controller->i_d_des = out.i_d;
	controller->i_q_des = dir*out.i_q;
	controller->t_cmd = dir*out.torque*GR;
	controller->t_avail = dir*out.torque_envelope*GR;
	controller->fw_int = 0.0f;
}

void torque_control(ControllerStruct *controller){
	controller->t_ff_filt = (1.0f-T_FF_FILT_ALPHA)*controller->t_ff_filt + T_FF_FILT_ALPHA*controller->t_ff;
    float torque_des = controller->kp*(controller->p_des - controller->theta_mech) + controller->t_ff_filt + controller->kd*(controller->v_des - controller->dtheta_mech);
    controller->i_q_des = fast_fmaxf(fast_fminf(torque_des/(KT*GR), controller->i_max), -controller->i_max);
    if(controller->v_bus > V_BUS_MAX){controller->i_q_des = 0;}
    controller->i_d_des = 0.0f;

    }



void check_faults(ControllerStruct *controller){
	/* Latched software faults, checked every commutation cycle in all states.
	 * A nonzero fault word forces the FSM into FAULT_MODE (gates off) until
	 * the user explicitly exits to the menu.  The value that tripped each
	 * fault is captured for the fault report. */
	if(controller->v_bus > V_BUS_FAULT){
		if(!(controller->fault & FAULT_OV)){controller->fault_vbus = controller->v_bus;}
		controller->fault |= FAULT_OV;
	}
	/* Overcurrent is only checked while the gate drive is on.  With the FETs
	 * off the phase current is noise around zero, so a low threshold latches on
	 * nothing - and because a latched fault forces FAULT_MODE from any state,
	 * that locks the user out of the very menu needed to raise the limit.  A
	 * zero I_MAX (an erased chip, or 0.0 entered in setup, which is allowed)
	 * made that happen on the first control cycle after boot.
	 * Overvoltage above is deliberately still checked in every state: the bus
	 * can be driven over the limit with the gates off. */
	if(controller->gate_drive_enabled){
		float i_abs = fmaxf3(fabsf(controller->i_a), fabsf(controller->i_b), fabsf(controller->i_c));
		if(i_abs > controller->i_oc_limit){
			if(!(controller->fault & FAULT_OC)){controller->fault_iabs = i_abs;}
			controller->fault |= FAULT_OC;
		}
		/* The hardware got there first (a gate driver fault, a comparator
		 * trip): the outputs are already off.  Latch it, so the state machine
		 * leaves motor mode instead of winding up against a dead power stage */
		int hw = gate_driver_tripped();
		if(hw){
			if(!(controller->fault & FAULT_HW)){controller->fault_hw = hw;}
			controller->fault |= FAULT_HW;
		}
	}
}

void zero_commands(ControllerStruct * controller){
	controller->t_ff = 0;
	controller->kp = 0;
	controller->kd = 0;
	controller->p_des = 0;
	controller->v_des = 0;
	controller->i_q_des = 0;
	controller->throttle = 0;
	controller->throttle_mode = 0;
}
