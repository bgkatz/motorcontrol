/*
 * g4.h - what the STM32G4 platform code and a board's start-up code share
 */
#ifndef MCU_STM32G4_G4_H
#define MCU_STM32G4_G4_H

#include <stdint.h>
#include "stm32g4xx.h"

extern volatile uint32_t g4_ms;		// milliseconds since start-up (SysTick, the board's start-up code)

/* Start this cycle's encoder read.  Called from the PWM timer's compare
 * interrupt, ENC_LEAD before the currents are sampled */
void g4_encoder_start(void);

/* A phase-current comparator crossed its level.  Called from the comparator
 * interrupts; remembers which, for naming a trip */
void g4_comp_irq(void);

static inline void pin_write(GPIO_TypeDef *port, unsigned pin, int on){port->BSRR = on ? 1u << pin : 1u << (pin + 16u);}
static inline int pin_read(GPIO_TypeDef *port, unsigned pin){return (int)((port->IDR >> pin) & 1u);}
static inline void wait_cycles(uint32_t cycles){		// busy wait on the CPU cycle counter (enabled by the start-up code)
	uint32_t t0 = DWT->CYCCNT;
	while(DWT->CYCCNT - t0 < cycles){;}
}

#endif
