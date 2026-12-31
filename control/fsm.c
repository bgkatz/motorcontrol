/*
 * fsm.cpp
 *
 *  Created on: Mar 5, 2020
 *      Author: Ben
 */

#include "fsm.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "user_config.h"
#include "board.h"
#include "tuning.h"
#include "dq_table.h"
#include "structs.h"
#include "foc.h"
#include "math_ops.h"
#include "position_sensor.h"
#include "platform/gate_driver.h"
#include "platform/system.h"

 static void save_preferences(void);

 void run_fsm(FSMStruct * fsmstate){
	 /* run_fsm is run every commutation interrupt cycle */

	 /* A latched fault forces the fault state, from any state.  Clearing it
	  * requires explicitly exiting to the menu (esc or the CAN menu command) */
	 if((controller.fault != 0) && (fsmstate->state != FAULT_MODE) && (fsmstate->next_state != FAULT_MODE)){
		 fsmstate->next_state = FAULT_MODE;
		 fsmstate->ready = 0;
	 }

	 /* state transition management */
	 if(fsmstate->next_state != fsmstate->state){
		 fsm_exit_state(fsmstate);		// safely exit the old state
		 if(fsmstate->ready){			// if the previous state is ready, enter the new state
			 fsmstate->state = fsmstate->next_state;
			 fsm_enter_state(fsmstate);
		 }
	 }

	 switch(fsmstate->state){
		 case MENU_MODE:
			 break;

		 case CALIBRATION_MODE:
			 if(comm_encoder_cal.failed){
				 update_fsm(fsmstate, MENU_CMD);	// abort back to the menu, which disables the gate drive on exit
			 }
			 else if(!comm_encoder_cal.done_ordering){
				 order_phases(&comm_encoder, &controller, &comm_encoder_cal, controller.loop_count);
			 }
			 else if(!comm_encoder_cal.done_cal){
				 calibrate_encoder(&comm_encoder, &controller, &comm_encoder_cal, controller.loop_count);
			 }
			 /* Once done_cal is set, idle here.  The main loop (run_fsm_slow) saves
			  * the result to flash and exits to the menu - flash writes stall the
			  * CPU for far too long to do them in this interrupt */

			 break;

		 case MOTOR_MODE:{
			 /* If CAN has timed out, reset all commands */
			 /* CAN_TIMEOUT is in 25 us units; the counter is in control cycles */
			 int timeout_cycles = (int)((float)CAN_TIMEOUT*(CAN_TIMEOUT_TICK/DT));
			 if((CAN_TIMEOUT > 0 ) && (controller.timeout > timeout_cycles)){
				 zero_commands(&controller);
			 }
			 /* Otherwise, commutate */

			 torque_control(&controller);
			 isr_stamp(6);
			 current_reference(&controller, &comm_encoder);
			 isr_stamp(7);
			 commutate(&controller, &comm_encoder);
			 isr_stamp(8);

			 /* Stop counting once past the threshold so the counter can't
			  * overflow during long sessions with the CAN watchdog disabled */
			 if(controller.timeout <= timeout_cycles){controller.timeout++;}
			 break;
		 }

		 case SETUP_MODE:
			 break;

		 case ENCODER_MODE:
			 break;		// encoder data is printed by the main loop

		 case FAULT_MODE:
			 break;		// gates off, wait for the user to clear the fault

		 case INIT_TEMP_MODE:
			 break;
	 }

 }

 void fsm_enter_state(FSMStruct * fsmstate){
	 /* Called when entering a new state
	  * Do necessary setup   */

		switch(fsmstate->state){
				case MENU_MODE:
				fsmstate->print_pending = 1;	// main loop prints the menu
				break;
			case SETUP_MODE:
				fsmstate->print_pending = 1;	// main loop prints the setup screen
				break;
			case ENCODER_MODE:
				//printf("Entering Encoder Mode\r\n");
				break;
			case MOTOR_MODE:

				//printf("Entering Motor Mode\r\n");
				led_set(1);
				reset_foc(&controller);
				gate_enable();
				controller.gate_drive_enabled = 1;
				break;
			case FAULT_MODE:
				/* Make sure the gate drive is off no matter what state we
				 * faulted out of, and report through the main loop */
				gate_disable();
				controller.gate_drive_enabled = 0;
				reset_foc(&controller);
				zero_commands(&controller);
				led_set(0);
				fsmstate->print_pending = 1;
				break;
			case CALIBRATION_MODE:
				//printf("Entering Calibration Mode\r\n");
				/* zero out all calibrations before starting */

				comm_encoder_cal.done_cal = 0;
				comm_encoder_cal.done_ordering = 0;
				comm_encoder_cal.started = 0;
				comm_encoder_cal.failed = 0;
				comm_encoder_cal.sample_count = 0;	// so the main loop doesn't stream samples left over from a previous calibration
				comm_encoder.e_zero = 0;
				memset(&comm_encoder.offset_lut, 0, sizeof(comm_encoder.offset_lut));
				gate_enable();
				controller.gate_drive_enabled = 1;
				break;

		}
 }

 void fsm_exit_state(FSMStruct * fsmstate){
	 /* Called when exiting the current state
	  * Do necessary cleanup  */

		switch(fsmstate->state){
			case MENU_MODE:
				//printf("Leaving Main Menu\r\n");
				fsmstate->ready = 1;
				break;
			case SETUP_MODE:
				//printf("Leaving Setup Menu\r\n");
				fsmstate->ready = 1;
				break;
			case ENCODER_MODE:
				//printf("Leaving Encoder Mode\r\n");
				fsmstate->ready = 1;
				break;
			case MOTOR_MODE:
				/* Don't stop commutating if there are high currents or FW happening */
				//if( (fabs(controller.i_q_filt)<1.0f) && (fabs(controller.i_d_filt)<1.0f) ){
					fsmstate->ready = 1;
					gate_disable();
					controller.gate_drive_enabled = 0;
					reset_foc(&controller);
					//printf("Leaving Motor Mode\r\n");
					led_set(0);
				//}
				zero_commands(&controller);		// Set commands to zero
				break;
			case CALIBRATION_MODE:
				//printf("Exiting Calibration Mode\r\n");
				gate_disable();
				controller.gate_drive_enabled = 0;
				fsmstate->ready = 1;
				break;
			case FAULT_MODE:
				controller.fault = 0;	// leaving the fault state is what clears the fault
				fsmstate->ready = 1;
				break;
		}

 }

 void update_fsm(FSMStruct * fsmstate, char fsm_input){
	 /*update_fsm is only run when new state-change information is received
	  * on serial terminal input or CAN input
	  */
	if(fsm_input == MENU_CMD){	// escape to exit to rest mode
		fsmstate->next_state = MENU_MODE;
		fsmstate->ready = 0;
		return;
	}
	switch(fsmstate->state){
		case MENU_MODE:
			switch (fsm_input){
				case CAL_CMD:
					fsmstate->next_state = CALIBRATION_MODE;
					fsmstate->ready = 0;
					break;
				case MOTOR_CMD:
					fsmstate->next_state = MOTOR_MODE;
					fsmstate->ready = 0;
					break;
				case ENCODER_CMD:
					fsmstate->next_state = ENCODER_MODE;
					fsmstate->ready = 0;
					break;
				case SETUP_CMD:
					fsmstate->next_state = SETUP_MODE;
					fsmstate->ready = 0;
					break;
				case ZERO_CMD:
					fsmstate->zero_pending = 1;		// main loop samples the position and saves it to flash
					break;
				}
			break;
		case SETUP_MODE:
			if(fsmstate->cmd_pending){break;}	// drop input until the main loop has processed the pending command
			if(fsm_input == ENTER_CMD){
				fsmstate->cmd_pending = 1;		// main loop runs process_user_input
				break;
			}
			if(fsmstate->bytecount == 0){
				fsmstate->cmd_id = fsm_input;
				fsmstate->bytecount++;
			}
			else if(fsmstate->bytecount < sizeof(fsmstate->cmd_buff)){	// drop excess characters, and keep the last byte null so atoi/atof always see a terminated string
				fsmstate->cmd_buff[fsmstate->bytecount-1] = fsm_input;
				fsmstate->bytecount++;
			}
			/* If enter is typed, process user input */

			break;

		case ENCODER_MODE:
			break;
		case MOTOR_MODE:
			break;
		case FAULT_MODE:
			break;		// only the escape-to-menu above is accepted while faulted
	}
 }


 void enter_menu_state(void){
	    //drv.disable_gd();
	    //reset_foc(&controller);
	    //gpio.enable->write(0);
	    printf("\n\r\n\r");
	    printf(" Commands:\n\r");
	    printf(" m - Motor Mode\n\r");
	    printf(" c - Calibrate Encoder\n\r");
	    printf(" s - Setup\n\r");
	    printf(" e - Display Encoder\n\r");
	    printf(" z - Set Zero Position\n\r");
	    printf(" esc - Exit to Menu\n\r");

	    //gpio.led->write(0);
 }

 void enter_setup_state(void){
	    printf("\r\n Configuration Options \n\r");
	    printf(" %-4s %-31s %-5s %-6s %-2s\r\n", "prefix", "parameter", "min", "max", "current value");
	    printf("\r\n Motor:\r\n");
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "g", "Gear Ratio", "0", "-", GR);
	    printf(" %-4s %-31s %-5s %-6s %.5f\n\r", "k", "Torque Constant (N-m/A)", "0", "-", KT);
	    printf(" %-4s %-31s %-5s %-6s %.5f\n\r", "r", "Phase Resistance (ohm)", "0", "10", R_PHASE);
	    printf(" %-4s %-31s %-5s %-6s %.2f\n\r", "n", "D-axis Inductance (uH)", "0", "10000", L_D*1e6f);
	    printf(" %-4s %-31s %-5s %-6s %.2f\n\r", "o", "Q-axis Inductance (uH)", "0", "10000", L_Q*1e6f);
	    printf("      (r, n and o all set: current loop gains from them.  Any 0: default gains)\n\r");
	    printf("\r\n Control:\r\n");
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "b", "Current Bandwidth (Hz)", "100", "2000", I_BW);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "l", "Current Limit (A)", "0.0", "75.0", I_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "p", "Max Position Setpoint (rad)", "-", "-", P_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "v", "Max Velocity Setpoint (rad)/s", "-", "-", V_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "x", "Max Position Gain (N-m/rad)", "0.0", "1000.0", KP_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "d", "Max Velocity Gain (N-m/rad/s)", "0.0", "5.0", KD_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "f", "FW Current Limit (A)", "0.0", "33.0", I_FW_MAX);
	    //printf(" %-4s %-31s %-5s %-6s %.1f\n\r", "h", "Temp Cutoff (C) (0 = none)", "0", "150", TEMP_MAX);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "c", "Continuous Current (A)", "0.0", "40.0", I_MAX_CONT);
	    printf(" %-4s %-31s %-5s %-6s %.3f\n\r", "a", "Calibration Current (A)", "0.0", "20.0", I_CAL);
	    if(dq_table_present()){
	    	printf(" %-4s %-31s %-5s %-6s %d\n\r", "u", "Use d/q Current Table", "0", "1", DQ_TABLE_EN);
	    	if(dq_table_i_max() > I_MAX){printf("      (table is for %.1f A, above the current limit: not used)\n\r", dq_table_i_max());}
	    }
	    printf("\r\n CAN:\r\n");
	    printf(" %-4s %-31s %-5s %-6s %-5i\n\r", "i", "CAN ID", "0", "127", CAN_ID);
	    printf(" %-4s %-31s %-5s %-6s %-5i\n\r", "m", "CAN TX ID", "0", "127", CAN_MASTER);
	    printf(" %-4s %-31s %-5s %-6s %d\n\r", "t", "CAN Timeout (x25 us)(0 = none)", "0", "100000", CAN_TIMEOUT);
	    printf(" \n\r To change a value, type 'prefix''value''ENTER'\n\r e.g. 'b1000''ENTER'\r\n ");
	    printf("VALUES NOT ACTIVE UNTIL POWER CYCLE! \n\r\n\r");
 }

 void process_user_input(FSMStruct * fsmstate){
	 /* Collects user input from serial (maybe eventually CAN) and updates settings */

	 switch (fsmstate->cmd_id){
		 case 'b':
			 I_BW = fmaxf(fminf(atof(fsmstate->cmd_buff), 2000.0f), 100.0f);
			 printf("I_BW set to %f\r\n", I_BW);
			 break;
		 case 'i':
			 CAN_ID = atoi(fsmstate->cmd_buff);
			 if(CAN_ID < 0){CAN_ID = 0;}
			 if(CAN_ID > 127){CAN_ID = 127;}	// only 7 bits of node ID - the upper 4 ID bits are the opcode
			 printf("CAN_ID set to %d\r\n", CAN_ID);
			 break;
		 case 'm':
			 CAN_MASTER = atoi(fsmstate->cmd_buff);
			 if(CAN_MASTER < 0){CAN_MASTER = 0;}
			 if(CAN_MASTER > 127){CAN_MASTER = 127;}
			 printf("CAN_TX_ID set to %d\r\n", CAN_MASTER);
			 break;
		 case 'l':
			 I_MAX = fmaxf(fminf(atof(fsmstate->cmd_buff), 75.0f), 0.0f);
			 printf("I_MAX set to %f\r\n", I_MAX);
			 break;
		 case 'f':
			 I_FW_MAX = fmaxf(fminf(atof(fsmstate->cmd_buff), 33.0f), 0.0f);
			 printf("I_FW_MAX set to %f\r\n", I_FW_MAX);
			 break;
		 case 't':
			 CAN_TIMEOUT = atoi(fsmstate->cmd_buff);
			 printf("CAN_TIMEOUT set to %d\r\n", CAN_TIMEOUT);
			 break;
		 case 'h':
			 TEMP_MAX = fmaxf(fminf(atof(fsmstate->cmd_buff), 150.0f), 0.0f);
			 printf("TEMP_MAX set to %f\r\n", TEMP_MAX);
			 break;
		 case 'c':
			 I_MAX_CONT = fmaxf(fminf(atof(fsmstate->cmd_buff), 40.0f), 0.0f);
			 printf("I_MAX_CONT set to %f\r\n", I_MAX_CONT);
			 break;
		 case 'a':
			 I_CAL = fmaxf(fminf(atof(fsmstate->cmd_buff), 20.0f), 0.0f);
			 printf("I_CAL set to %f\r\n", I_CAL);
			 break;
		 case 'g':
			 GR = fmaxf(atof(fsmstate->cmd_buff), .001f);	// Limit prevents divide by zero if user tries to enter zero
			 printf("GR set to %f\r\n", GR);
			 break;
		 case 'k':
			 KT = fmaxf(atof(fsmstate->cmd_buff), 0.0001f);	// Limit prevents divide by zero.  Seems like a reasonable LB?
			 printf("KT set to %f\r\n", KT);
			 break;
		 case 'r':
			 R_PHASE = motor_constant(atof(fsmstate->cmd_buff), R_PHASE_LIMIT);
			 printf("R_PHASE set to %f\r\n", R_PHASE);
			 break;
		 case 'n':
			 L_D = motor_constant(1e-6f*atof(fsmstate->cmd_buff), L_PHASE_LIMIT);
			 printf("L_D set to %f uH\r\n", L_D*1e6f);
			 break;
		 case 'o':
			 L_Q = motor_constant(1e-6f*atof(fsmstate->cmd_buff), L_PHASE_LIMIT);
			 printf("L_Q set to %f uH\r\n", L_Q*1e6f);
			 break;
		 case 'u':
			 DQ_TABLE_EN = (atoi(fsmstate->cmd_buff) == 1) ? 1 : 0;
			 printf("DQ_TABLE_EN set to %d%s\r\n", DQ_TABLE_EN, dq_table_present() ? "" : " (no table in this build)");
			 break;
		 case 'x':
			 KP_MAX = fmaxf(atof(fsmstate->cmd_buff), 0.0f);
			 printf("KP_MAX set to %f\r\n", KP_MAX);
			 break;
		 case 'd':
			 KD_MAX = fmaxf(atof(fsmstate->cmd_buff), 0.0f);
			 printf("KD_MAX set to %f\r\n", KD_MAX);
			 break;
		 case 'p':
			 P_MAX = fmaxf(atof(fsmstate->cmd_buff), 0.0f);
			 P_MIN = -P_MAX;
			 printf("P_MAX set to %f\r\n", P_MAX);
			 break;
		 case 'v':
			 V_MAX = fmaxf(atof(fsmstate->cmd_buff), 0.0f);
			 V_MIN = -V_MAX;
			 printf("V_MAX set to %f\r\n", V_MAX);
			 break;
		 default:
			 printf("\n\r '%c' Not a valid command prefix\n\r\n\r", fsmstate->cmd_id);
			 break;

		 }

	 /* Write new settings to flash */
	 save_preferences();

	 enter_setup_state();

	 fsmstate->bytecount = 0;
	 fsmstate->cmd_id = 0;
	 memset(&fsmstate->cmd_buff, 0, sizeof(fsmstate->cmd_buff));
 }

 static void save_preferences(void){
	 /* Write settings to flash.  Erasing a config sector stalls the whole
	  * CPU (including the commutation interrupt) for up to ~0.5 seconds, so this
	  * must only be called from the main loop, in states where the gate drive
	  * is off.  Kick the watchdog first so the stall can't trip it. */
	 watchdog_kick();
	 if(!preference_writer_save(&prefs)){
		 printf("\n\r!!! Preference save failed - config unchanged in flash !!!\r\n");
	 }
	 watchdog_kick();
 }

 void run_fsm_slow(FSMStruct * fsmstate){
	 /* All the slow, non-realtime state machine work: printing and flash writes.
	  * Called from the main loop every millisecond or so - never from an interrupt.
	  * The fast ISR (run_fsm) hands work over here through the *_pending flags. */

	 static int cal_samples_printed = 0;
	 static int encoder_print_count = 0;

	 /* Print the menu/setup screen after a state change */
	 if(fsmstate->print_pending){
		 fsmstate->print_pending = 0;
		 if(fsmstate->state == MENU_MODE){enter_menu_state();}
		 else if(fsmstate->state == SETUP_MODE){enter_setup_state();}
		 else if(fsmstate->state == FAULT_MODE){
			 printf("\n\r!!! FAULT - gate drive disabled !!!\r\n");
			 if(controller.fault & FAULT_OV){printf("  Overvoltage: bus hit %.2f V (limit %.1f V)\r\n", controller.fault_vbus, V_BUS_FAULT);}
			 if(controller.fault & FAULT_OC){printf("  Overcurrent: phase current hit %.1f A (limit %.1f A)\r\n", controller.fault_iabs, controller.i_oc_limit);}
			 if(controller.fault & FAULT_HW){printf("  Power stage protection tripped (code %d)\r\n", controller.fault_hw);}
			 printf("  esc (or the CAN menu command) to clear\r\n");
		 }
	 }

	 /* Process a completed setup command */
	 if(fsmstate->cmd_pending){
		 if(fsmstate->state == SETUP_MODE){process_user_input(fsmstate);}
		 fsmstate->cmd_pending = 0;
	 }

	 /* Zero the mechanical position and save it */
	 if(fsmstate->zero_pending){
		 fsmstate->zero_pending = 0;
		 if(fsmstate->state == MENU_MODE){	// only with the gate drive off
			 M_ZERO = comm_encoder.count;
			 save_preferences();
			 printf("\n\r  Saved new zero position:  %d\n\r\n\r", M_ZERO);
		 }
	 }

	 /* Restart into the CAN bootloader (requested over CAN, see can_boot_cmd).
	  * Only from the menu, where the gate drive is already off - checked again
	  * here in case the state changed since the request */
	 if(fsmstate->bootloader_pending){
		 fsmstate->bootloader_pending = 0;
		 if((fsmstate->state == MENU_MODE) && (fsmstate->next_state == MENU_MODE)){
			 printf("\n\r  Restarting into the CAN bootloader for a firmware update\n\r");
			 delay_ms(5);		// let the CAN acknowledgement out
			 system_enter_bootloader();	// power stage off, then reset.  Does not return
		 }
	 }

	 if(fsmstate->state == CALIBRATION_MODE){
		 /* Stream out new calibration samples as they're taken (forward pass only -
		  * sample_count counts back down during the reverse pass) */
		 while(cal_samples_printed < comm_encoder_cal.sample_count){
			 printf("%d %d\r\n", cal_samples_printed, comm_encoder_cal.error_arr[cal_samples_printed]);
			 cal_samples_printed++;
		 }

		 /* When calibration finishes, exit to the menu first (the state transition
		  * in the ISR disables the gate drive), then save the results to flash */
		 if(comm_encoder_cal.done_ordering && comm_encoder_cal.done_cal){
			 update_fsm(fsmstate, MENU_CMD);
			 delay_ms(1);		// a few commutation cycles, so the transition has happened
			 E_ZERO = comm_encoder_cal.ezero;
			 memcpy(&comm_encoder.offset_lut, comm_encoder_cal.lut_arr, sizeof(comm_encoder.offset_lut));
			 memcpy(&ENCODER_LUT, comm_encoder_cal.lut_arr, sizeof(comm_encoder_cal.lut_arr));
			 save_preferences();
			 printf("E_ZERO: %d  %f\r\n", E_ZERO, TWO_PI_F*fmodf((comm_encoder.ppairs*(float)(-E_ZERO))/((float)ENC_CPR), 1.0f));
			 for(int i = 0; i<N_LUT; i++){printf("%d %d\r\n", i, comm_encoder_cal.lut_arr[i]);}
			 comm_encoder_cal.done_cal = 0;		// consume, so this only runs once
			 comm_encoder_cal.done_ordering = 0;
		 }
	 }
	 else{
		 cal_samples_printed = 0;
	 }

	 /* Print encoder data a few times a second in encoder mode */
	 if(fsmstate->state == ENCODER_MODE){
		 if(++encoder_print_count >= 200){
			 encoder_print_count = 0;
			 ps_print(&comm_encoder, 0);
		 }
	 }

 }

 void enter_motor_mode(void){

 }

