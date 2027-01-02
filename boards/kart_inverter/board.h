/*
 * board.h - the kart inverter's logic board (bgkatz/kart_electronics:
 * docs/05_mcu_pin_plan.md, docs/06_schematic.md, docs/12_encoder_board.md)
 *
 * STM32G473RCT6 at 160 MHz from an 8 MHz crystal.  Six UCC21750 isolated
 * gate drivers on TIM8 (complementary outputs, dead time in the timer), three
 * LEM HO 100-P Hall current sensors on ADC1/2/3 and on six comparators that
 * break TIM8 in hardware, an MA600A / MA7xx angle sensor over RS-422 SPI,
 * FDCAN1, USART2 console.  No CubeMX project: board_init.c sets the
 * peripherals up on their registers.
 *
 * THIS FIRMWARE HAS NOT RUN ON THE BOARD YET.  The board's bring-up firmware
 * (kart_electronics firmware/logic_bringup, version 5) has: clock, serial
 * port, analog inputs, PWM outputs, dead time, fault-line trips, the encoder
 * port with an MA702 and the current sensors.  Values marked "to confirm"
 * are first guesses.
 */
#ifndef BOARD_H
#define BOARD_H

/* Clock */
#define F_CPU				160000000u		// system and timer clock, Hz

/* Peripherals and pins (docs/05_mcu_pin_plan.md) */
#define PWM_TIM				TIM8			// CH1-3 / CH1N-3N = U, V, W high / low side
#define ADC_U				ADC1			// injected conversion 1 of each: the three phase currents, together
#define ADC_V				ADC2
#define ADC_W				ADC3
#define ADC_VBUS			ADC2			// injected conversion 2: bus voltage (ADC1's is the sensor reference)
#define ENC_SPI				SPI1
#define ENC_CS				GPIOA, 4
#define CAN_FD				FDCAN1
#define CAN_STB				GPIOC, 4		// transceiver standby, high = standby
#define GD_EN				GPIOC, 5		// RST/EN of all six gate drivers
#define GD_RDY				GPIOB, 10		// high = every driver's supply is good
#define GD_NFLT				GPIOD, 2		// low = a driver reports a fault.  Also TIM8's break input
#define ISNS_NOCD			GPIOC, 9		// low = a current sensor's own over-current output.  Also break input 2
#define LED					GPIOA, 8		// status LED
#define LED_FAULT			GPIOA, 9

/* PWM and control loop */
#define PWM_PERIOD			.0001f			// 10 kHz, centre-aligned
#ifndef DT
#define DT					PWM_PERIOD		// Loop period.  A whole multiple of PWM_PERIOD
#endif
#define PWM_DEAD_TIME_NS	3000.0f			// between one switch of a leg going off and the other going on (to confirm)
#define BREAK_FILTER_NS		300.0f			// a fault input must last this long to trip: rides through switching spikes (to confirm)
#define DTC_MAX 			0.98f			// Max duty cycle (to confirm)
#define DTC_MIN 			0.02f			// Min duty cycle (to confirm)

/* Phase current: HO 100-P, 8 mV/A about a 2.5 V reference, through a 0.667
 * divider into a 12-bit ADC with a 3.3 V reference */
#define ADC_VREF			3.3f
#define ISNS_V_PER_A		(0.008f*0.667f)
#define ISNS_ZERO_V			(2.5f*0.667f)
#define I_SCALE				(ADC_VREF/4095.0f/ISNS_V_PER_A)		// Amps per A/D count, 0.151
/* +1 if a sensor's output rises with current flowing out of the inverter into
 * the motor terminal, -1 if it falls.  The wrong sign is positive feedback.
 * Measured on the first board, 2027-01-01 (kart_electronics
 * docs/05_mcu_pin_plan.md): all three read positive for current INTO the
 * module.  The comparators follow the raw signal: the "positive" trip of a
 * phase is current into the module */
#define ISNS_SIGN			(-1)
#define I_TRIP				225.0f			// hardware trip on either polarity of any phase current, A

/* Bus voltage: 5 mV per volt */
#define V_SCALE 			(ADC_VREF/4095.0f/0.005f)			// Bus volts per A/D count, 0.161
/* Pack: 72 cells in series, about 295 V charged (302 V at 4.2 V per cell).
 * Ratings on the bus: DC-link and snubber capacitors 500 V, module 650 V
 * (turn-off adds 20-75 V to the bus at the device), bus sensing reads to 660 V.
 * The soft limit leaves the pack's rise under regeneration some room; the
 * fault leaves 140 V below the capacitors for what happens after the outputs
 * are off (a motor above base speed then rectifies into the bus) */
#define V_BUS_MAX			320.0f			// torque command is cut above this (soft limit)
#define V_BUS_FAULT			360.0f			// hard overvoltage limit - latches a fault and disables the gate drive

/* Encoder: 16 clocks per angle word, the angle latched when chip select
 * falls.  The link through four RS-422 transceivers and the cable is good
 * for about 3 MHz; 160 MHz divides to 1.25, 2.5 or 5 MHz */
#define ENC_CPR				65536			// Encoder counts per revolution
#define INV_CPR				1.0f/ENC_CPR
#define ENC_READ_WORD		0x0000			// Encoder read command
#define ENC_SPI_DIV			5				// clock = F_CPU / 2^(ENC_SPI_DIV+1): 5 = 2.5 MHz, 6 = 1.25 MHz
#define ENC_SPI_MODE		0				// SPI mode 0 or 3
/* The read is started ENC_LEAD before the instant the currents are sampled,
 * and collected in the control interrupt, which starts about 5.5 us after
 * that instant (the time the conversions take).  The transfer lasts
 * 0.5 us + 16 clocks: ENC_LEAD + 5.5 us must cover it, or the control
 * interrupt waits for the rest.  At 1.25 MHz use 10 us */
#define ENC_LEAD			.000004f
/* What the sensor itself adds: +-0.5 us on an MA600A, 8 us typical / 10 us
 * maximum on an MA702 / MA730 / MA732.  The boards are fitted with MA702s */
#define ENC_LATENCY			.000009f
/* How old the angle is when the currents are sampled.  The control code
 * advances the electrical angle by speed * ENC_AGE (position_sensor.c) */
#define ENC_AGE				(ENC_LEAD + ENC_LATENCY)
#define EN_ENC_LINEARIZATION 1				// Enable/disable encoder linearization

#endif
