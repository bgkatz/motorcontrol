/*
 * platform/encoder.h - commutation position sensor
 */
#ifndef PLATFORM_ENCODER_H
#define PLATFORM_ENCODER_H

/* One absolute position reading, 0..ENC_CPR-1 (ENC_CPR is in board.h).
 * Called from the control interrupt */
int encoder_read(void);

#endif
