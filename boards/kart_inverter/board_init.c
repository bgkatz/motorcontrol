/*
 * board_init.c - the kart inverter's start-up code: clock, pins, peripheral
 * set-up, interrupt handlers and main().  What the CubeMX project in Core/
 * is to the F446 board, written on the registers (the set-up follows the
 * board's bring-up firmware, kart_electronics firmware/logic_bringup).
 *
 * Everything is left safe: gate drivers held in reset, timer outputs off,
 * PWM counter stopped.  control/app.c and the platform code
 * (mcu/stm32g4/platform_g4.c) take it from there.
 *
 * NOT RUN ON HARDWARE YET (the bring-up firmware it follows has been, up to
 * its version 5).
 */
#include <stdio.h>
#include "g4.h"
#include "board.h"
#include "bootloader_if.h"
#include "app.h"
#include "structs.h"
#include "version.h"
#include "platform/gate_driver.h"
#include "platform/system.h"

volatile uint32_t g4_ms;
static int on_hsi;					// the crystal did not start: running from the internal oscillator

/* Image header for the CAN bootloader this board will get, and for the
 * update protocol's GET_INFO today.  tools/fw_image.py fills in size and CRC */
const boot_image_header_t image_header __attribute__((section(".image_header"), used)) = {
	.magic = BOOT_HDR_MAGIC,
	.size = BOOT_HDR_UNSTAMPED,
	.crc = BOOT_HDR_UNSTAMPED,
	.board_id = BOOT_BOARD_ID,
	.version = {.f = VERSION_NUM},
	.reserved = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu},
};

/* Until there is a bootloader, the first two words of flash - where the
 * processor looks after a reset - point at the application */
extern uint32_t g_pfnVectors[];
extern uint32_t _estack;
void Reset_Handler(void);
const void *const boot_stub[2] __attribute__((section(".boot_stub"), used)) = {&_estack, Reset_Handler};

void SystemInit(void){
	SCB->CPACR |= 0xFu << 20;						// FPU on
	SCB->VTOR = (uint32_t)g_pfnVectors;				// the application's own vector table, not the start of flash
}

static void pin_cfg(GPIO_TypeDef *g, unsigned pin, unsigned mode, unsigned af, unsigned pull){
	/* mode: 0 in, 1 out, 2 alternate, 3 analog; pull: 0 none, 1 up, 2 down; medium speed */
	g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFu << ((pin & 7u)*4u))) | (af << ((pin & 7u)*4u));
	g->PUPDR = (g->PUPDR & ~(3u << (pin*2u))) | (pull << (pin*2u));
	g->OSPEEDR = (g->OSPEEDR & ~(3u << (pin*2u))) | (1u << (pin*2u));
	g->MODER = (g->MODER & ~(3u << (pin*2u))) | (mode << (pin*2u));
}

static void clock_init(void){
	/* 8 MHz crystal / 2 x 80 = 320 MHz; / 2 = 160 MHz system, / 4 = 80 MHz for the CAN controller */
	RCC->CR |= RCC_CR_HSEON;
	for(uint32_t i = 0; (i < 400000u) && !(RCC->CR & RCC_CR_HSERDY); i++){;}		// tens of ms at 16 MHz
	on_hsi = !(RCC->CR & RCC_CR_HSERDY);
	PWR->CR5 &= ~PWR_CR5_R1MODE;						// core voltage boost, needed above 150 MHz
	while(PWR->SR2 & PWR_SR2_VOSF){;}
	FLASH->ACR = FLASH_ACR_LATENCY_4WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN | FLASH_ACR_DBG_SWEN;
	while((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS){;}
	uint32_t src = on_hsi ? (RCC_PLLCFGR_PLLSRC_HSI | (3u << RCC_PLLCFGR_PLLM_Pos))		// 16 MHz / 4
						  : (RCC_PLLCFGR_PLLSRC_HSE | (1u << RCC_PLLCFGR_PLLM_Pos));
	RCC->PLLCFGR = src | (80u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN | RCC_PLLCFGR_PLLQEN
				 | (1u << RCC_PLLCFGR_PLLQ_Pos);		// R = 2 (code 0), Q = 4 (code 1)
	RCC->CR |= RCC_CR_PLLON;
	while(!(RCC->CR & RCC_CR_PLLRDY)){;}
	RCC->CFGR = RCC_CFGR_HPRE_DIV2 | RCC_CFGR_SW_PLL;	// half speed first, as ST requires above 80 MHz
	while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL){;}
	for(volatile uint32_t i = 0; i < 200u; i++){;}
	RCC->CFGR = RCC_CFGR_SW_PLL;
	if(!on_hsi){RCC->CR |= RCC_CR_CSSON;}				// a dying crystal breaks the PWM and raises an NMI
}

static void adc_on(ADC_TypeDef *a){
	a->CR = 0;											// out of deep power-down
	a->CR = ADC_CR_ADVREGEN;
	delay_ms(1);
	a->CR |= ADC_CR_ADCAL;
	while(a->CR & ADC_CR_ADCAL){;}
	delay_ms(1);
	a->ISR = ADC_ISR_ADRDY;
	a->CR |= ADC_CR_ADEN;
	while(!(a->ISR & ADC_ISR_ADRDY)){;}
	a->CFGR = ADC_CFGR_JQDIS | ADC_CFGR_OVRMOD;
}

static void adc_init(void){
	/* The timer's update event (TRGO) starts the injected group of all
	 * three ADCs.  40 MHz, 92.5-cycle sampling (2.3 us: the dividers are
	 * 6.7 k behind 150 pF), two conversions each:
	 *   first, together:  ADC1 = U (PA1),    ADC2 = V (PA0),     ADC3 = W (PB13)
	 *   second, +2.6 us:  ADC1 = REF (PB1),  ADC2 = VBUS (PB11), ADC3 = W again (keeps the three in step)
	 * They are started, and the end-of-sequence interrupt enabled, by the
	 * platform code */
	pin_cfg(GPIOA, 0, 3, 0, 0);
	pin_cfg(GPIOA, 1, 3, 0, 0);
	pin_cfg(GPIOB, 1, 3, 0, 0);
	pin_cfg(GPIOB, 11, 3, 0, 0);
	pin_cfg(GPIOB, 13, 3, 0, 0);
	ADC12_COMMON->CCR = ADC_CCR_CKMODE;					// HCLK / 4 = 40 MHz
	ADC345_COMMON->CCR = ADC_CCR_CKMODE;
	adc_on(ADC1);
	adc_on(ADC2);
	adc_on(ADC3);
	ADC1->SMPR1 = 5u << 6;								// channel 2
	ADC1->SMPR2 = 5u << 6;								// channel 12
	ADC2->SMPR1 = 5u << 3;								// channel 1
	ADC2->SMPR2 = 5u << 12;								// channel 14
	ADC3->SMPR1 = 5u << 15;								// channel 5
	const uint32_t trig = (1u << ADC_JSQR_JL_Pos) | (9u << ADC_JSQR_JEXTSEL_Pos) | (1u << ADC_JSQR_JEXTEN_Pos);	// TIM8_TRGO, rising edge
	ADC1->JSQR = trig | (2u << ADC_JSQR_JSQ1_Pos) | (12u << ADC_JSQR_JSQ2_Pos);
	ADC2->JSQR = trig | (1u << ADC_JSQR_JSQ1_Pos) | (14u << ADC_JSQR_JSQ2_Pos);
	ADC3->JSQR = trig | (5u << ADC_JSQR_JSQ1_Pos) | (5u << ADC_JSQR_JSQ2_Pos);
}

static uint32_t dac_code(float volts){
	float c = volts/ADC_VREF*4095.0f + 0.5f;
	return c < 0.0f ? 0u : (c > 4095.0f ? 4095u : (uint32_t)c);
}

static void trips_init(void){
	/* Six comparators on the three current signals, their levels from
	 * internal DAC channels (no pins).  The levels assume a 3.3 V supply:
	 * the DACs are ratiometric to it and the sensors are not */
	const uint32_t internal = 3u;						// to on-chip peripherals only, no buffer
	uint32_t hi = dac_code(ISNS_ZERO_V + I_TRIP*ISNS_V_PER_A), lo = dac_code(ISNS_ZERO_V - I_TRIP*ISNS_V_PER_A);
	DAC2->MCR = DAC_MCR_HFSEL_0 | internal;
	DAC3->MCR = DAC_MCR_HFSEL_0 | internal | (internal << 16);
	DAC4->MCR = DAC_MCR_HFSEL_0 | internal | (internal << 16);
	DAC2->CR = DAC_CR_EN1;
	DAC3->CR = DAC_CR_EN1 | DAC_CR_EN2;
	DAC4->CR = DAC_CR_EN1;
	DAC3->DHR12R1 = hi;									// COMP1 (U), COMP3 (V)
	DAC4->DHR12R1 = hi;									// COMP5 (W)
	DAC3->DHR12R2 = lo;									// COMP2 (U), COMP4 (V)
	DAC2->DHR12R1 = lo;									// COMP7 (W)
	delay_ms(1);

	pin_cfg(GPIOA, 7, 3, 0, 0);
	pin_cfg(GPIOB, 0, 3, 0, 0);
	pin_cfg(GPIOB, 14, 3, 0, 0);
	/* Negative input 4 = DAC3_CH1 (COMP1, 3), DAC3_CH2 (COMP2, 4), DAC4_CH1
	 * (COMP5); 5 = DAC2_CH1 (COMP7).  The negative trips are inverted here,
	 * so every output is high when its level is passed */
	const uint32_t neg = COMP_CSR_POLARITY | COMP_CSR_EN;
	COMP1->CSR = (4u << COMP_CSR_INMSEL_Pos) | COMP_CSR_EN;
	COMP2->CSR = (4u << COMP_CSR_INMSEL_Pos) | neg;
	COMP3->CSR = (4u << COMP_CSR_INMSEL_Pos) | COMP_CSR_EN;
	COMP4->CSR = (4u << COMP_CSR_INMSEL_Pos) | neg;
	COMP5->CSR = (4u << COMP_CSR_INMSEL_Pos) | COMP_CSR_EN;
	COMP7->CSR = (5u << COMP_CSR_INMSEL_Pos) | neg;
	delay_ms(1);

	/* Edges remembered so that a trip can be named afterwards.  The
	 * comparator lines are unmasked by gate_enable, for one interrupt each
	 * (g4_comp_irq) */
	SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~(0xFu << 8)) | (3u << 8);	// line 2 = PD2 (nFLT)
	EXTI->FTSR1 |= 1u << 2;
	EXTI->RTSR1 |= (3u << 21) | (7u << 29);				// COMP1-5, either edge
	EXTI->FTSR1 |= (3u << 21) | (7u << 29);
	EXTI->RTSR2 |= 1u << 1;								// COMP7
	EXTI->FTSR2 |= 1u << 1;
}

static uint32_t dtg_encode(float ns, float f_dts){
	/* dead-time generator: steps of 1, 2, 8 or 16 periods of f_dts */
	float t = ns*(f_dts/1e9f);
	if(t < 127.5f){return (uint32_t)(t + 0.5f);}
	if(t < 255.0f){return 0x80u | ((uint32_t)(t/2.0f + 0.5f) - 64u);}
	if(t < 508.0f){return 0xC0u | ((uint32_t)(t/8.0f + 0.5f) - 32u);}
	return 0xE0u | (((uint32_t)(t/16.0f + 0.5f) - 32u) & 0x1Fu);
}

static uint32_t filter_encode(float ns){
	/* the shortest break filter that is at least this long: ns for each code at 160 MHz with f_dts = 80 MHz */
	static const uint16_t NS[16] = {0, 13, 25, 50, 150, 200, 300, 400, 600, 800, 1000, 1200, 1600, 2000, 2400, 3200};
	uint32_t i = 0;
	while((i < 15u) && ((float)NS[i] < ns)){i++;}
	return i;
}

static void pwm_init(void){
	/* Centre-aligned, PWM mode 1 with preloaded compare values on channels
	 * 1-3 and their complements, dead time from the timer.  Compare flags in
	 * both count directions (CMS = 3): channel 4, no output, times the
	 * encoder read.  Counter and main output enable stay off */
	PWM_TIM->CR1 = TIM_CR1_CMS | TIM_CR1_ARPE | TIM_CR1_CKD_0;			// dead-time and filter clock f_dts = 80 MHz
	PWM_TIM->CR2 = TIM_CR2_MMS_1;										// update event -> TRGO -> ADCs
	PWM_TIM->ARR = (uint32_t)((float)F_CPU*PWM_PERIOD*0.5f + 0.5f);
	PWM_TIM->CCMR1 = TIM_CCMR1_OC1PE | (6u << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC2PE | (6u << TIM_CCMR1_OC2M_Pos);
	PWM_TIM->CCMR2 = TIM_CCMR2_OC3PE | (6u << TIM_CCMR2_OC3M_Pos);
	PWM_TIM->CCR1 = 0;
	PWM_TIM->CCR2 = 0;
	PWM_TIM->CCR3 = 0;
	PWM_TIM->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE;
	/* Break sources are ORed and must be active high: the two fault pins are
	 * inverted, the comparators already are high when tripped */
	uint32_t af1 = TIM1_AF1_BKINE | TIM1_AF1_BKINP | TIM1_AF1_BKCMP1E | TIM1_AF1_BKCMP3E | TIM1_AF1_BKCMP5E;
#ifndef LOGIC_BOARD_ALONE
	af1 |= TIM1_AF1_BKCMP2E | TIM1_AF1_BKCMP4E | TIM1_AF1_BKCMP7E;		// with no sensor fitted the signal sits at 0 V, past the negative level
#endif
	PWM_TIM->AF1 = af1;
	PWM_TIM->AF2 = TIM1_AF2_BK2INE | TIM1_AF2_BK2INP;
	uint32_t f = filter_encode(BREAK_FILTER_NS);
	/* OSSI / OSSR: with the outputs disabled the pins are still driven, to
	 * their idle level (low = switch off) */
	PWM_TIM->BDTR = TIM_BDTR_BKE | TIM_BDTR_BKP | TIM_BDTR_BK2E | TIM_BDTR_BK2P | TIM_BDTR_OSSI | TIM_BDTR_OSSR
				  | dtg_encode(PWM_DEAD_TIME_NS, (float)F_CPU*0.5f) | (f << TIM_BDTR_BKF_Pos) | (f << TIM_BDTR_BK2F_Pos);
	DBGMCU->APB2FZ |= DBGMCU_APB2FZ_DBG_TIM8_STOP;		// halted in the debugger: counter stopped, outputs off
	SYSCFG->CFGR2 |= SYSCFG_CFGR2_CLL;					// processor lock-up breaks the PWM
	PWM_TIM->EGR = TIM_EGR_UG;
	PWM_TIM->SR = 0;
	pin_cfg(GPIOD, 2, 2, 4, 0);							// BKIN = nFLT
	pin_cfg(GPIOC, 9, 2, 6, 0);							// BKIN2 = nOCD
	for(unsigned i = 0; i < 3; i++){
		pin_cfg(GPIOC, 6 + i, 2, 4, 0);					// CH1-3
		pin_cfg(GPIOC, 10 + i, 2, 4, 0);				// CH1N-3N
	}
}

static void watchdog_init(void){
	/* Independent watchdog, kicked by the control interrupt, about 4 s as
	 * on the F446 (CLAUDE.md) */
	DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;	// paused while halted on a breakpoint
	IWDG->KR = 0xCCCC;									// start (also turns the LSI on)
	IWDG->KR = 0x5555;									// enable register access
	IWDG->PR = 0x3;										// /32: about 1 kHz
	IWDG->RLR = 4000;
	for(uint32_t i = 0; (i < 2000000u) && IWDG->SR; i++){;}
	IWDG->KR = 0xAAAA;
}

static void board_init(void){
	/* Gate drivers held in reset before anything else (the pin's pull-down
	 * holds it until here) */
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIODEN | RCC_AHB2ENR_GPIOFEN;
	(void)RCC->AHB2ENR;
	pin_write(GD_EN, 0);
	pin_cfg(GPIOC, 5, 1, 0, 0);

	RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN | RCC_APB1ENR1_USART2EN | RCC_APB1ENR1_FDCANEN;
	(void)RCC->APB1ENR1;
	PWR->CR3 |= PWR_CR3_UCPD_DBDIS;						// USB-C pull-downs off PB4 (encoder MISO) and PB6
	clock_init();
	RCC->CCIPR = (RCC->CCIPR & ~RCC_CCIPR_FDCANSEL) | RCC_CCIPR_FDCANSEL_0;		// CAN from PLL Q
	RCC->AHB2ENR |= RCC_AHB2ENR_ADC12EN | RCC_AHB2ENR_ADC345EN | RCC_AHB2ENR_DAC2EN | RCC_AHB2ENR_DAC3EN | RCC_AHB2ENR_DAC4EN;
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN | RCC_APB2ENR_TIM8EN | RCC_APB2ENR_SPI1EN;
	(void)RCC->APB2ENR;
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;		// CPU cycle counter: short waits, interrupt timing
	DWT->CYCCNT = 0;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	SysTick_Config(F_CPU/1000u);

	pin_cfg(GPIOA, 8, 1, 0, 0);							// LEDs
	pin_cfg(GPIOA, 9, 1, 0, 0);
	pin_cfg(GPIOB, 10, 0, 0, 0);						// GD_RDY; the pull-ups are on the board

	/* Console: USART2 at 115200 */
	pin_cfg(GPIOA, 2, 2, 7, 0);
	pin_cfg(GPIOA, 3, 2, 7, 1);
	USART2->BRR = (F_CPU + 57600u)/115200u;
	USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;

	trips_init();
	pwm_init();
	adc_init();

	/* Encoder port: SPI1, 16-bit words, chip select by hand */
	pin_write(ENC_CS, 1);
	pin_cfg(GPIOA, 4, 1, 0, 0);
	ENC_SPI->CR1 = 0;
	ENC_SPI->CR2 = 15u << SPI_CR2_DS_Pos;
	ENC_SPI->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | ((uint32_t)ENC_SPI_DIV << SPI_CR1_BR_Pos)
				 | (ENC_SPI_MODE ? (SPI_CR1_CPOL | SPI_CR1_CPHA) : 0u);
	ENC_SPI->CR1 |= SPI_CR1_SPE;
	for(unsigned i = 3; i < 6; i++){pin_cfg(GPIOB, i, 2, 5, 0);}

	/* CAN: transceiver in standby until the controller is started */
	pin_write(CAN_STB, 1);
	pin_cfg(GPIOC, 4, 1, 0, 0);
	pin_cfg(GPIOA, 11, 2, 9, 0);
	pin_cfg(GPIOA, 12, 2, 9, 0);
}

int main(void){
	board_init();

	/* Started first, so that a hang anywhere from here on resets the chip.
	 * The control interrupt kicks it once running */
	watchdog_init();

	if(on_hsi){
		pin_write(LED_FAULT, 1);
		printf("\r\n!!! The crystal did not start: running from the internal oscillator, CAN timing is not to be trusted !!!\r\n");
	}

	/* Everything from here on is board-independent (control/app.c) */
	app_load_config();
	app_start();

	for(;;){
		delay_ms(1);
		app_slow_loop();
	}
}

/* ---- Console ---- */
int __io_putchar(int ch){
	while(!(USART2->ISR & USART_ISR_TXE)){;}
	USART2->TDR = (uint8_t)ch;
	return 0;
}

void USART2_IRQHandler(void){
	uint32_t isr = USART2->ISR;
	if(isr & (USART_ISR_ORE | USART_ISR_NE | USART_ISR_FE | USART_ISR_PE)){
		/* A line error: clear it and drop the byte rather than act on garbage */
		USART2->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
		(void)USART2->RDR;
	}
	else if(isr & USART_ISR_RXNE){
		update_fsm(&state, (char)USART2->RDR);
	}
}

/* ---- Interrupts ---- */
void SysTick_Handler(void){g4_ms++;}

#ifdef ISR_TIMING
/* Bench diagnostic (make EXTRA_DEFS=-DISR_TIMING), read from a debugger:
 * the same record as the F446's (Core/Src/stm32f4xx_it.c), in CPU cycles */
volatile struct {
	uint32_t run_last, run_min, run_max;			// entry to exit, cycles
	uint32_t period_last, period_min, period_max;	// entry to entry, cycles
	uint32_t count, late;
	uint32_t period_nominal;			// cycles per control period, set by the debugger (0 = late not counted)
	uint32_t reset;
	uint32_t t_prev, started;
	uint32_t stage_last[12], stage_max[12];
} isr_timing;

void isr_stamp(int stage){
	uint32_t t = DWT->CYCCNT - isr_timing.t_prev;
	isr_timing.stage_last[stage] = t;
	if(t > isr_timing.stage_max[stage]){isr_timing.stage_max[stage] = t;}
}

static inline uint32_t isr_timing_enter(void){
	uint32_t t = DWT->CYCCNT;
	uint32_t period = t - isr_timing.t_prev;
	if(!isr_timing.started || isr_timing.reset){
		isr_timing.started = 1;
		isr_timing.reset = 0;
		isr_timing.run_min = 0xFFFFFFFF; isr_timing.run_max = 0;
		isr_timing.period_min = 0xFFFFFFFF; isr_timing.period_max = 0;
		isr_timing.count = 0; isr_timing.late = 0;
		for(int i = 0; i < 12; i++){isr_timing.stage_last[i] = 0; isr_timing.stage_max[i] = 0;}
	}
	else{
		isr_timing.period_last = period;
		if(period < isr_timing.period_min){isr_timing.period_min = period;}
		if(period > isr_timing.period_max){isr_timing.period_max = period;}
		if(isr_timing.period_nominal && (period > isr_timing.period_nominal + (isr_timing.period_nominal>>1))){isr_timing.late++;}
	}
	isr_timing.t_prev = t;
	return t;
}

static inline void isr_timing_exit(uint32_t t_in){
	uint32_t run = DWT->CYCCNT - t_in;
	isr_timing.run_last = run;
	if(run < isr_timing.run_min){isr_timing.run_min = run;}
	if(run > isr_timing.run_max){isr_timing.run_max = run;}
	isr_timing.count++;
}
#endif

/* The control interrupt: the injected conversions the PWM timer started
 * have finished (adc_sample clears the flags) */
void ADC1_2_IRQHandler(void){
#ifdef ISR_TIMING
	uint32_t t_in = isr_timing_enter();
#endif
	control_isr();		// control/app.c
#ifdef ISR_TIMING
	isr_timing_exit(t_in);
#endif
}

/* Channel 4's compare event, ENC_LEAD before the currents are sampled */
void TIM8_CC_IRQHandler(void){
	PWM_TIM->SR = ~TIM_SR_CC4IF;
	g4_encoder_start();
}

void COMP1_2_3_IRQHandler(void){g4_comp_irq();}
void COMP4_5_6_IRQHandler(void){g4_comp_irq();}
void COMP7_IRQHandler(void){g4_comp_irq();}

static void die(void){
	/* Processor fault, or the crystal stopped: power stage off and wait for
	 * the watchdog */
	fault_shutdown();
	pin_write(LED_FAULT, 1);
	for(;;){;}
}

void HardFault_Handler(void){die();}
void MemManage_Handler(void){die();}
void BusFault_Handler(void){die();}
void UsageFault_Handler(void){die();}
void NMI_Handler(void){
	RCC->CICR = RCC_CICR_CSSC;
	die();
}
