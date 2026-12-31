/*
 * structs.h
 *
 *  Created on: Mar 5, 2020
 *      Author: Ben
 */

#ifndef STRUCTS_H
#define STRUCTS_H




#include <stdint.h>
#include "position_sensor.h"
#include "preference_writer.h"
#include "fsm.h"
#include "foc.h"
#include "calibration.h"
#include "can_protocol.h"

/* Global Structs */
extern ControllerStruct controller;
extern ObserverStruct observer;
extern FSMStruct state;
extern EncoderStruct comm_encoder;
extern PreferenceWriter prefs;
extern CalStruct comm_encoder_cal;
extern CANTxMessage can_tx;
extern CANRxMessage can_rx;

#endif
