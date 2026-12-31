/*
 * app.c
 *
 * Start-up, the control interrupt and the main loop, with no knowledge of
 * the hardware they run on (see app.h and platform/).
 */
#include <stdio.h>
#include <string.h>
#include "app.h"
#include "structs.h"
#include "board.h"
#include "user_config.h"
#include "math_ops.h"
#include "version.h"
#include "platform/pwm.h"
#include "platform/gate_driver.h"
#include "platform/system.h"

/* Flash Registers */
float __float_reg[64];
int __int_reg[256];
PreferenceWriter prefs;

/* Structs for control, etc */
ControllerStruct controller;
ObserverStruct observer;
FSMStruct state;
EncoderStruct comm_encoder;
CalStruct comm_encoder_cal;
CANTxMessage can_tx;
CANRxMessage can_rx;

void control_isr(void){
	/* Kick the watchdog - if this loop ever stops running, the chip resets */
	watchdog_kick();
	isr_stamp(0);

	/* Sample ADCs */
	analog_sample(&controller);
	isr_stamp(1);

	/* Sample position sensor */
	ps_sample(&comm_encoder, DT);
	isr_stamp(4);

	/* Check for latched faults (overvoltage, overcurrent) */
	check_faults(&controller);
	isr_stamp(5);

	/* Run Finite State Machine */
	run_fsm(&state);
	isr_stamp(9);

	/* Check for CAN messages */
	can_tx_rx();
	isr_stamp(10);

	/* increment loop count */
	controller.loop_count++;
}

void app_load_config(void){
	/* Load settings from flash */
	preference_writer_load(&prefs);

	/* First boot after the CAN bootloader was installed: the config was found
	 * where older firmware kept it (the flash now used for staging firmware
	 * updates).  Write it to its new home straight away, before an update can
	 * overwrite the old copy.  Nothing is running yet, so the erase stall is
	 * harmless. */
	int config_moved = 0;
	if(prefs.migrate){
		watchdog_kick();
		config_moved = preference_writer_save(&prefs) ? 1 : -1;
		watchdog_kick();
	}

	/* On an erased chip nothing was loaded and the registers are still zero from
	 * BSS - and zero is a legal-looking value for most of them, so the checks
	 * below cannot tell "never set" from "set to zero".  That matters: a zero
	 * I_MAX makes the overcurrent threshold zero, so current-sense noise latches
	 * a fault on the first control cycle and the FSM is forced back to
	 * FAULT_MODE before the menu can be used to fix it.  Mark everything unset
	 * so the sanitization supplies real defaults.
	 *
	 * ENCODER_LUT is deliberately left zeroed: zero is the correct "no
	 * correction" state until calibration runs. */
	if(!prefs.loaded){
		for(int i = 0; i < 64; i++){__float_reg[i] = NAN;}
		E_ZERO = -1;
		M_ZERO = -1;
		CAN_ID = -1;
		CAN_MASTER = -1;
		CAN_TIMEOUT = -1;
		PHASE_ORDER = 0;
	}

	/* Sanitize configs in case flash is empty*/
	if(E_ZERO==-1){E_ZERO = 0;}
	if(M_ZERO==-1){M_ZERO = 0;}
	if(isnan(I_BW) || I_BW==-1){I_BW = 1000;}
	if(isnan(I_MAX) || I_MAX ==-1){I_MAX=40;}
	if(isnan(I_FW_MAX) || I_FW_MAX ==-1){I_FW_MAX=0;}
	if((CAN_ID < 0) || (CAN_ID > 127)){CAN_ID = 1;}			// 7-bit node ID - the upper 4 CAN ID bits are the opcode
	if((CAN_MASTER < 0) || (CAN_MASTER > 127)){CAN_MASTER = 0;}
	if(CAN_TIMEOUT==-1){CAN_TIMEOUT = 1000;}
	if(isnan(R_NOMINAL) || R_NOMINAL==-1){R_NOMINAL = 0.0f;}
	if(isnan(TEMP_MAX) || TEMP_MAX==-1){TEMP_MAX = 125.0f;}
	if(isnan(I_MAX_CONT) || I_MAX_CONT==-1){I_MAX_CONT = 14.0f;}
	if(isnan(I_CAL)||I_CAL==-1){I_CAL = 5.0f;}
	if(isnan(PPAIRS) || PPAIRS==-1){PPAIRS = 21.0f;}
	if(isnan(GR) || GR==-1){GR = 1.0f;}
	if(isnan(KT) || KT==-1){KT = 1.0f;}
	if(isnan(KP_MAX) || KP_MAX==-1){KP_MAX = 500.0f;}
	if(isnan(KD_MAX) || KD_MAX==-1){KD_MAX = 5.0f;}
	if(isnan(P_MAX)){P_MAX = 12.5f;}
	if(isnan(P_MIN)){P_MIN = -12.5f;}
	if(isnan(V_MAX)){V_MAX = 65.0f;}
	if(isnan(V_MIN)){V_MIN = -65.0f;}
	/* Motor resistance and inductance: zero means "not set", and the current
	 * loop then keeps its default gains (init_controller_params).  No
	 * firmware before these were used ever wrote them, so an old config has
	 * NaN (erased flash) or zero here */
	if(!(R_PHASE > 0.0f) || isinf(R_PHASE)){R_PHASE = 0.0f;}
	if(!(L_D > 0.0f) || isinf(L_D)){L_D = 0.0f;}
	if(!(L_Q > 0.0f) || isinf(L_Q)){L_Q = 0.0f;}
	if(DQ_TABLE_EN != 1){DQ_TABLE_EN = 0;}		// never written by older firmware: -1 on an erased chip
	/* Not used by the control loop today, but must not be left as NaN */
	if(isnan(R_TH)){R_TH = 0.0f;}
	if(isnan(C_TH)){C_TH = 0.0f;}
	if(isnan(THETA_MIN)){THETA_MIN = 0.0f;}
	if(isnan(THETA_MAX)){THETA_MAX = 0.0f;}

	printf("\r\nFirmware Version Number: %.2f\r\n", VERSION_NUM);
	if(config_moved == 1){printf("Stored config moved to its new flash location\r\n");}
	if(config_moved == -1){printf("!!! Moving the stored config failed - will retry on the next boot !!!\r\n");}

	if(system_reset_was_watchdog()){
		printf("!!! Last reset caused by the watchdog - control loop stopped running !!!\r\n");
	}
}

void app_start(void){
	/* Controller Setup */
	init_controller_params(&controller);

	/* calibration "encoder" zeroing */
	memset(&comm_encoder_cal.cal_position, 0, sizeof(EncoderStruct));

	/* commutation encoder setup */
	comm_encoder.m_zero = M_ZERO;
	comm_encoder.e_zero = E_ZERO;
	comm_encoder.ppairs = PPAIRS;
	if(EN_ENC_LINEARIZATION){memcpy(&comm_encoder.offset_lut, &ENCODER_LUT, sizeof(comm_encoder.offset_lut));}	// Copy the linearization lookup table
	else{memset(&comm_encoder.offset_lut, 0, sizeof(comm_encoder.offset_lut));}
	ps_warmup(&comm_encoder, 100);			// clear the noisy data when the encoder first turns on

	/* Turn on sampling and PWM.  The PWM timer triggers current/voltage
	 * sampling, so it must be running before zero_current() below can sample
	 * anything */
	pwm_start();
	controller.dtc_u = 0.0f;
	controller.dtc_v = 0.0f;
	controller.dtc_w = 0.0f;
	set_dtc(&controller);				// command all phases low before the gate driver wakes up

	/* Gate driver setup, with the current sense offsets measured once its
	 * amplifiers are configured */
	gate_driver_setup(I_MAX);
	zero_current(&controller);
	delay_ms(1);
	gate_driver_setup_finish();
	controller.gate_drive_enabled = 0;
	delay_ms(1);
	printf("ADC A OFFSET: %d     ADC B OFFSET: %d\r\n", controller.adc_a_offset, controller.adc_b_offset);

	/* CAN setup.  RX is polled from the control interrupt */
	can_tx_init(&can_tx);
	can_bus_init(CAN_ID);

	/* Start the FSM */
	state.state = MENU_MODE;
	state.next_state = MENU_MODE;
	state.ready = 1;
	state.print_pending = 1;	// print the menu on power-up

	/* Turn on interrupts */
	system_start();
}

void app_slow_loop(void){
	static int count = 0;

	/* Slow state machine work: printing, flash saves.  All of it was moved
	 * out of the interrupts so it can't stall commutation */
	run_fsm_slow(&state);

	/* Check the gate driver's fault status every ~100 ms */
	if(++count >= 100){
		count = 0;
		gate_driver_poll_faults();
	}
}
