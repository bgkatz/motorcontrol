/*
 * tuning.h - control-loop tuning that is not a property of the board
 *
 * Constants that are "per control cycle" are written as the value they were
 * tuned with at 40 kHz times RATE_SCALE, so a board with another loop period
 * (DT in its board.h) gets the same behaviour in time.  At 40 kHz RATE_SCALE
 * is exactly 1 and the numbers are bit for bit the old ones.
 */
#ifndef TUNING_H
#define TUNING_H

#include "board.h"

#define DT_TUNED		.000025f					// the loop period the per-cycle constants below were tuned at
#define RATE_SCALE		(DT/DT_TUNED)
#define PER_CYCLE(x)	(((x)*RATE_SCALE) < 1.0f ? ((x)*RATE_SCALE) : 1.0f)	// a first-order filter coefficient or integrator step; never above 1

/* Current controller */
#define K_SCALE 			0.00012f			// Loop gain (Volts/Amp) per Hz of current-loop bandwidth
#define KI_D 				PER_CYCLE(0.045f)	// PI zero, radians per cycle (1800 rad/s)
#define KI_Q 				PER_CYCLE(0.045f)
#define OVERMODULATION 		1.0f				// 1.0 = no overmodulation
#define CURRENT_FILT_ALPHA	PER_CYCLE(.1f)		// 1st order d/q current filter (not used in control); 250 us
#define VBUS_FILT_ALPHA		PER_CYCLE(.1f)		// 1st order bus voltage filter; 250 us
#define T_FF_FILT_ALPHA		PER_CYCLE(.1f)		// 1st order feed-forward torque command filter; 250 us

/* d/q table: the fraction of the modulator's voltage limit the table may plan
 * to use.  The rest is the current loop's room to move.  A board can set its
 * own in board.h */
#ifndef DQ_TABLE_V_MARGIN
#define DQ_TABLE_V_MARGIN	0.95f
#endif

/* d/q table: filter on the speed that sets the table's flux limit (4 ms),
 * and the fraction that stands for "no torque" on one side of zero (the
 * lookup takes the side, motoring or regeneration, from the sign) */
#ifndef DQ_SPEED_FILT_ALPHA
#define DQ_SPEED_FILT_ALPHA	PER_CYCLE(.00625f)
#endif
#define DQ_PCT_ZERO			1e-6f

/* The CAN command timeout (CAN_TIMEOUT, stored in the config and readable
 * over CAN) is in units of 25 us - control cycles of the first board */
#define CAN_TIMEOUT_TICK	.000025f

#endif
