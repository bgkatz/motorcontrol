/*
 * platform/can_bus.h - CAN frames in and out
 */
#ifndef PLATFORM_CAN_BUS_H
#define PLATFORM_CAN_BUS_H

#include <stdint.h>

#define CAN_FRAME_MAX	8		// payload bytes.  Grows to 64 with CAN-FD

typedef struct{
	uint32_t id;				// 11-bit standard ID
	uint8_t len;
	uint8_t data[CAN_FRAME_MAX];
} CanFrame;

/* Accept frames whose low 7 ID bits are node_id (any opcode), and start */
void can_bus_init(int node_id);

/* 1 and a frame if one is waiting.  Polled from the control interrupt */
int can_bus_poll(CanFrame *frame);

/* Queue a frame for transmission.  Never blocks */
void can_bus_send(const CanFrame *frame);

/* The controller's own view of bus health: transmit and receive error
 * counters (0-255) and the last error code (0 = none) */
void can_bus_errors(uint32_t *tec, uint32_t *rec, uint32_t *lec);

#endif
