/*
 * can_protocol.c
 *
 * The CAN command and telemetry protocol (see the table in can_protocol.h).
 * Everything here runs in the control interrupt.
 */
#include <string.h>
#include "can_protocol.h"
#include "dq_table.h"
#include "board.h"
#include "user_config.h"
#include "math_ops.h"
#include "structs.h"
#include "version.h"
#include "platform/system.h"


void can_tx_init(CANTxMessage *msg){
	msg->frame.len = 7; 				// overwritten by each pack function
	msg->frame.id = CAN_MASTER;			// overwritten by each pack function
	msg->reply_var_a = CAN_VAR_POSITION;	// default telemetry reply until CAN_OP_SET_REPLY_FORMAT changes it
	msg->reply_var_b = CAN_VAR_VELOCITY;
}

/// CAN Reply Packet Structure ///
/// 16 bit position, between -4*pi and 4*pi
/// 12 bit velocity, between -30 and + 30 rad/s
/// 12 bit current, between -40 and 40;
/// CAN Packet is 5 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], current[11-8]]
/// 4: [current[7-0]]
void pack_reply(CANTxMessage *msg, uint8_t id, float p, float v, float t, float vb){
    int p_int = float_to_uint(p, P_MIN, P_MAX, 16);
    int v_int = float_to_uint(v, V_MIN, V_MAX, 12);
    int t_int = float_to_uint(t, -(I_MAX+SENSE_BUFFER)*KT*GR, (I_MAX+SENSE_BUFFER)*KT*GR, 12);
    int vb_int = float_to_uint(vb, VB_MIN, VB_MAX, 8);
    msg->frame.id = CAN_MASTER;
    msg->frame.len = 7;
    msg->frame.data[0] = id;
    msg->frame.data[1] = p_int>>8;
    msg->frame.data[2] = p_int&0xFF;
    msg->frame.data[3] = v_int>>4;
    msg->frame.data[4] = ((v_int&0xF)<<4) + (t_int>>8);
    msg->frame.data[5] = t_int&0xFF;
    msg->frame.data[6] = vb_int;
    }

/// CAN Command Packet Structure ///
/// 16 bit position command, between -4*pi and 4*pi
/// 12 bit velocity command, between -30 and + 30 rad/s
/// 12 bit kp, between 0 and 500 N-m/rad
/// 12 bit kd, between 0 and 100 N-m*s/rad
/// 12 bit feed forward torque, between -18 and 18 N-m
/// CAN Packet is 8 8-bit words
/// Formatted as follows.  For each quantity, bit 0 is LSB
/// 0: [position[15-8]]
/// 1: [position[7-0]]
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], kp[11-8]]
/// 4: [kp[7-0]]
/// 5: [kd[11-4]]
/// 6: [kd[3-0], torque[11-8]]
/// 7: [torque[7-0]]
void unpack_cmd(const CANRxMessage *msg, float *commands){
        int p_int = (msg->data[0]<<8)|msg->data[1];
        int v_int = (msg->data[2]<<4)|(msg->data[3]>>4);
        int kp_int = ((msg->data[3]&0xF)<<8)|msg->data[4];
        int kd_int = (msg->data[5]<<4)|(msg->data[6]>>4);
        int t_int = ((msg->data[6]&0xF)<<8)|msg->data[7];

        commands[0] = uint_to_float(p_int, P_MIN, P_MAX, 16);
        commands[1] = uint_to_float(v_int, V_MIN, V_MAX, 12);
        commands[2] = uint_to_float(kp_int, KP_MIN, KP_MAX, 12);
        commands[3] = uint_to_float(kd_int, KD_MIN, KD_MAX, 12);
        commands[4] = uint_to_float(t_int, -I_MAX*KT*GR, I_MAX*KT*GR, 12);
    //printf("Received   ");
    //printf("%.3f  %.3f  %.3f  %.3f  %.3f   %.3f", controller->p_des, controller->v_des, controller->kp, controller->kd, controller->t_ff, controller->i_q_ref);
    //printf("\n\r");
    }

/// Float Variable Read Reply ///
/// Response to a CAN_OP_READ_VAR request
/// 0:   [CAN ID]
/// 1:   [variable ID]
/// 2-5: [float32, little-endian]
void pack_float_reply(CANTxMessage *msg, uint8_t var_id, float value){
    msg->frame.id = CAN_MASTER;
    msg->frame.len = 6;
    msg->frame.data[0] = CAN_ID;
    msg->frame.data[1] = var_id;
    memcpy(&msg->frame.data[2], &value, sizeof(float));	// Cortex-M4 is little-endian
    }

/// Float Variable Pair Read Reply ///
/// Response to a 3-byte CAN_OP_READ_VAR request: two variables in one frame.
/// 0-3: [float32_a, little-endian]
/// 4-7: [float32_b, little-endian]
/// No room for the CAN_ID/var_id echo - the master matches replies to requests by order
void pack_float_pair_reply(CANTxMessage *msg, float value_a, float value_b){
    msg->frame.id = CAN_MASTER;
    msg->frame.len = 8;
    memcpy(&msg->frame.data[0], &value_a, sizeof(float));
    memcpy(&msg->frame.data[4], &value_b, sizeof(float));
    }

/// Telemetry Reply ///
/// Reply to the ID-opcode protocol (opcodes 1-5): two variables as float32.
/// Sent with ID = (CAN_OP_TELEMETRY<<7) | CAN_ID, so the master identifies
/// the sender from the ID bits and the full payload carries data.
/// 0-3: [float32 var_a, little-endian]
/// 4-7: [float32 var_b, little-endian]
void pack_telemetry_reply(CANTxMessage *msg, uint8_t var_a, uint8_t var_b){
    float value_a = can_read_variable(var_a);
    float value_b = can_read_variable(var_b);
    msg->frame.id = (CAN_OP_TELEMETRY<<7) | CAN_ID;
    msg->frame.len = 8;
    memcpy(&msg->frame.data[0], &value_a, sizeof(float));
    memcpy(&msg->frame.data[4], &value_b, sizeof(float));
    }

/// Unpack two float32s from a command frame ///
/// Returns 0 (and leaves the outputs unusable) if either is NaN,
/// so garbage frames can't inject NaN into the control loop
int can_unpack_two_floats(const CANRxMessage *msg, float *a, float *b){
    memcpy(a, &msg->data[0], sizeof(float));
    memcpy(b, &msg->data[4], sizeof(float));
    return !(isnan(*a) || isnan(*b));
    }

/// Look up a variable by ID for the float read protocol ///
/// Called from the commutation interrupt, so everything here must be fast
float can_read_variable(uint8_t var_id){
    switch(var_id){
        case CAN_VAR_POSITION:		return comm_encoder.angle_multiturn/GR;
        case CAN_VAR_VELOCITY:		return comm_encoder.velocity/GR;
        case CAN_VAR_I_Q:			return controller.i_q_filt;
        case CAN_VAR_I_D:			return controller.i_d_filt;
        case CAN_VAR_TORQUE:		return controller.i_q_filt*KT*GR;
        case CAN_VAR_V_BUS:			return controller.v_bus_filt;
        case CAN_VAR_V_Q:			return controller.v_q;
        case CAN_VAR_V_D:			return controller.v_d;
        case CAN_VAR_I_A:			return controller.i_a;
        case CAN_VAR_I_B:			return controller.i_b;
        case CAN_VAR_I_C:			return controller.i_c;
        case CAN_VAR_THETA_ELEC:	return comm_encoder.elec_angle;
        case CAN_VAR_FW_INT:		return controller.fw_int;
        case CAN_VAR_FAULT:			return (float)controller.fault;

        /* Read-only config and status.  All plain register/struct loads, so this
         * costs the interrupt nothing beyond the wider jump table */
        case CAN_VAR_P_MAX:			return P_MAX;
        case CAN_VAR_V_MAX:			return V_MAX;
        case CAN_VAR_KP_MAX:		return KP_MAX;
        case CAN_VAR_KD_MAX:		return KD_MAX;
        case CAN_VAR_I_MAX:			return I_MAX;
        case CAN_VAR_KT:			return KT;
        case CAN_VAR_GR:			return GR;
        case CAN_VAR_CAN_TIMEOUT:	return (float)CAN_TIMEOUT;
        case CAN_VAR_VERSION:		return VERSION_NUM;
        case CAN_VAR_MODE:			return (float)state.state;

        /* Bus health, as the CAN controller sees it */
        case CAN_VAR_CAN_TEC:
        case CAN_VAR_CAN_REC:
        case CAN_VAR_CAN_LEC:{
            uint32_t tec, rec, lec;
            can_bus_errors(&tec, &rec, &lec);
            return (float)((var_id == CAN_VAR_CAN_TEC) ? tec : ((var_id == CAN_VAR_CAN_REC) ? rec : lec));
        }

        case CAN_VAR_T_CMD:			return controller.t_cmd;
        case CAN_VAR_T_AVAIL:		return controller.t_avail;
        case CAN_VAR_THROTTLE:		return controller.throttle_mode ? controller.throttle : 0.0f;
        case CAN_VAR_DQ_TABLE:		return (float)(dq_table_present() + controller.dq_table_on);

        default:					return NAN;		// unknown ID reads back NaN
        }
    }

/// Firmware update commands (CAN_OP_BOOT_CMD) ///
/// The update itself is done by the CAN bootloader.  The application only
/// identifies itself (GET_INFO, so a host can tell which of the two it is
/// talking to) and restarts into the bootloader on request (ENTER).
/// Called from the commutation interrupt: packs a reply and returns 1 if
/// there is one to send.  The restart is handed to the main loop
int can_boot_cmd(const CANRxMessage *rx, uint32_t dlc, CANTxMessage *tx){
    if((dlc < 1) || (rx->data[0] & BOOT_CMD_DATA)){return 0;}		// data frames are never answered
    uint8_t cmd = rx->data[0];
    uint8_t status = BOOT_ST_WRONG_STATE;		// everything but GET_INFO and ENTER needs the bootloader
    uint32_t value = 0xFFFFFFFF, key;
    uint8_t extra = 0;

    tx->frame.id = (CAN_OP_BOOT_REPLY<<7) | CAN_ID;
    tx->frame.len = 2;
    tx->frame.data[0] = cmd;

    if(cmd == BOOT_CMD_GET_INFO){
        status = (dlc == 2) ? BOOT_ST_OK : BOOT_ST_BAD_CMD;
        switch((dlc == 2) ? rx->data[1] : 0xFF){
            case BOOT_INFO_MODE:
                value = BOOT_PROTO_VERSION | (BOOT_MAX_FRAME<<8) | ((uint32_t)BOOT_MAX_BLOCK<<16);
                extra = BOOT_MODE_APP;
                break;
            case BOOT_INFO_BOARD:
                value = BOOT_BOARD_ID;
                extra = BOOT_FLAG_MAIN_VALID | ((image_header.size != BOOT_HDR_UNSTAMPED) ? BOOT_FLAG_MAIN_STAMPED : 0);
                break;
            case BOOT_INFO_SLOT_SIZE:	value = BOOT_SLOT_SIZE; break;
            case BOOT_INFO_APP_VERSION:	value = image_header.version.u; break;
            case BOOT_INFO_APP_CRC:		value = image_header.crc; break;
            case BOOT_INFO_APP_SIZE:	value = image_header.size; break;
            case BOOT_INFO_UID0:
            case BOOT_INFO_UID1:
            case BOOT_INFO_UID2:		value = system_uid(rx->data[1] - BOOT_INFO_UID0); break;
            case BOOT_INFO_BL_VERSION:	value = system_bootloader_version(); break;
            default:					if(status == BOOT_ST_OK){status = BOOT_ST_BAD_ARG;} break;
        }
        tx->frame.len = 8;
        tx->frame.data[2] = (dlc == 2) ? rx->data[1] : 0;
        memcpy(&tx->frame.data[3], &value, 4);
        tx->frame.data[7] = extra;
    }
    else if(cmd == BOOT_CMD_ENTER){
        memcpy(&key, &rx->data[1], 4);
        if(dlc != 5){status = BOOT_ST_BAD_CMD;}
        else if(key != BOOT_KEY){status = BOOT_ST_BAD_KEY;}
        else if((state.state == MENU_MODE) && (state.next_state == MENU_MODE)){
            /* Gate drive is off.  The main loop does the restart, after this reply has gone out */
            state.bootloader_pending = 1;
            status = BOOT_ST_OK;
        }
    }
    tx->frame.data[1] = status;
    return 1;
    }


void can_tx_rx(void){

	if(!can_bus_poll(&can_rx)){
		return;		// no message pending
	}

	/* The 11-bit CAN ID is (opcode << 7) | node_id - see the table in can_protocol.h.
	 * The hardware filter only accepts this node's ID, so just dispatch on
	 * the opcode.  Malformed frames (wrong length, NaN floats) are ignored */
	uint32_t opcode = CAN_OPCODE(can_rx.id);
	uint32_t dlc = can_rx.len;
	int send_telemetry_reply = 0;
	float f_a, f_b;

	switch(opcode){

		case CAN_OP_LEGACY:
			if(dlc == 8){
				/* Legacy protocol: all 8-byte frames.  Reply with the packed telemetry */
				pack_reply(&can_tx, CAN_ID,  comm_encoder.angle_multiturn/GR, comm_encoder.velocity/GR, controller.i_q_filt*KT*GR, controller.v_bus_filt);	// Pack response
				can_bus_send(&can_tx.frame);	// Send response

				/* Check for special Commands: bytes 0-6 all 0xFF, command in byte 7 */
				int special = (can_rx.data[0] & can_rx.data[1] & can_rx.data[2] & can_rx.data[3] & can_rx.data[4] & can_rx.data[5] & can_rx.data[6]) == 0xFF;
				if(special && (can_rx.data[7] == 0xFC)){
					update_fsm(&state, MOTOR_CMD);
				}
				else if(special && (can_rx.data[7] == 0xFD)){
					update_fsm(&state, MENU_CMD);
				}
				else if(special && (can_rx.data[7] == 0xFE)){
					update_fsm(&state, ZERO_CMD);
				}
				else{
					unpack_cmd(&can_rx, controller.commands);	// Unpack commands
					controller.throttle_mode = 0;
					controller.timeout = 0;						// Reset timeout counter
				}
			}
			else if((dlc == 2) && (can_rx.data[0] == CAN_LEGACY_READ_VAR)){
				/* Legacy single float read */
				pack_float_reply(&can_tx, can_rx.data[1], can_read_variable(can_rx.data[1]));
				can_bus_send(&can_tx.frame);
			}
			else if((dlc == 3) && (can_rx.data[0] == CAN_LEGACY_READ_VAR)){
				/* Legacy float pair read */
				pack_float_pair_reply(&can_tx, can_read_variable(can_rx.data[1]), can_read_variable(can_rx.data[2]));
				can_bus_send(&can_tx.frame);
			}
			break;

		case CAN_OP_SET_PV:
			if((dlc == 8) && can_unpack_two_floats(&can_rx, &f_a, &f_b)){
				controller.p_des = fast_fmaxf(fast_fminf(f_a, P_MAX), P_MIN);
				controller.v_des = fast_fmaxf(fast_fminf(f_b, V_MAX), V_MIN);
				controller.throttle_mode = 0;
				controller.timeout = 0;
				send_telemetry_reply = 1;
			}
			break;

		case CAN_OP_SET_GAINS:
			if((dlc == 8) && can_unpack_two_floats(&can_rx, &f_a, &f_b)){
				controller.kp = fast_fmaxf(fast_fminf(f_a, KP_MAX), KP_MIN);
				controller.kd = fast_fmaxf(fast_fminf(f_b, KD_MAX), KD_MIN);
				controller.throttle_mode = 0;
				controller.timeout = 0;
				send_telemetry_reply = 1;
			}
			break;

		case CAN_OP_SET_TFF:
			if(dlc == 4){
				memcpy(&f_a, &can_rx.data[0], sizeof(float));
				if(!isnan(f_a)){
					controller.t_ff = fast_fmaxf(fast_fminf(f_a, I_MAX*KT*GR), -I_MAX*KT*GR);
					controller.throttle_mode = 0;
					controller.timeout = 0;
					send_telemetry_reply = 1;
				}
			}
			break;

		case CAN_OP_SET_THROTTLE:
			/* A fraction of the available torque.  From here on it alone
			 * sets the torque, until one of the commands above arrives */
			if(dlc == 4){
				memcpy(&f_a, &can_rx.data[0], sizeof(float));
				if(!isnan(f_a)){
					controller.throttle = fast_fmaxf(fast_fminf(f_a, 1.0f), -1.0f);
					controller.throttle_mode = 1;
					controller.timeout = 0;
					send_telemetry_reply = 1;
				}
			}
			break;

		case CAN_OP_SET_REPLY_FORMAT:
			/* Select which two variables come back in telemetry replies.
			 * Stored in RAM - re-send after a power cycle.  Doesn't reset the
			 * command timeout.  The reply acts as an ack, in the new format */
			if(dlc == 2){
				can_tx.reply_var_a = can_rx.data[0];
				can_tx.reply_var_b = can_rx.data[1];
				send_telemetry_reply = 1;
			}
			break;

		case CAN_OP_READ_VARS:
			/* One-shot read of one or two variables.  Doesn't change the
			 * configured reply format, and doesn't reset the command timeout -
			 * telemetry polling shouldn't keep a stale command alive */
			if(dlc == 2){
				pack_telemetry_reply(&can_tx, can_rx.data[0], can_rx.data[1]);
				can_bus_send(&can_tx.frame);
			}
			else if(dlc == 1){
				pack_telemetry_reply(&can_tx, can_rx.data[0], 0xFF);	// second slot reads back NaN
				can_bus_send(&can_tx.frame);
			}
			break;

		case CAN_OP_CONTROL:
			if(dlc == 1){
				if(can_rx.data[0] == CAN_CTRL_MOTOR_MODE){update_fsm(&state, MOTOR_CMD);}
				else if(can_rx.data[0] == CAN_CTRL_MENU_MODE){update_fsm(&state, MENU_CMD);}
				else if(can_rx.data[0] == CAN_CTRL_ZERO){update_fsm(&state, ZERO_CMD);}
			}
			break;

		case CAN_OP_BOOT_CMD:
			/* Firmware update: identify ourselves, or restart into the bootloader */
			if(can_boot_cmd(&can_rx, dlc, &can_tx)){
				can_bus_send(&can_tx.frame);
			}
			break;

		/* Unknown opcodes are ignored */
	}

	if(send_telemetry_reply){
		pack_telemetry_reply(&can_tx, can_tx.reply_var_a, can_tx.reply_var_b);
		can_bus_send(&can_tx.frame);
	}

}
