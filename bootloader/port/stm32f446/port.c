/*
 * port.c - STM32F446 hardware layer for the CAN bootloader.
 *
 * Register-level, no HAL and no interrupts: the bootloader is a single
 * polling loop.  Pin and clock choices follow the application
 * (boards/f446_3phase/board.h, Core/Src/can.c): 8 MHz HSE, CAN1 on PB8/PB9 at
 * 1 Mbit/s, gate driver enable on PA11, LED on PC5.
 */
#include <string.h>
#include "stm32f446xx.h"
#include "boot_shared.h"
#include "boot_port.h"

#define CLOCK_TIMEOUT		2000000		// loop iterations, ~1 s at the 16 MHz reset clock

static uint8_t can_node_id;

void SystemInit(void){
	/* Called by the startup code before main.  Deliberately empty: the
	 * fast path into the application must find the chip as reset left it */
}

void _init(void){}		// referenced by __libc_init_array; the C runtime's own copy isn't linked (-nostartfiles)

static void fatal(void){
	/* No working clock means no CAN.  Gate drive is already off; sit here
	 * with the LED on.  The application couldn't have run either */
	GPIOC->BSRR = GPIO_BSRR_BS5;
	for(;;){}
}

static void wait_flag(volatile uint32_t *reg, uint32_t mask, uint32_t value){
	for(uint32_t i = 0; i < CLOCK_TIMEOUT; i++){
		if((*reg & mask) == value){return;}
	}
	fatal();
}

void port_init(void){
	/* Gate driver off before anything else: ENABLE (PA11) driven low.
	 * The PWM pins stay high-impedance, as reset left them */
	RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
	(void)RCC->AHB1ENR;
	GPIOA->BSRR = GPIO_BSRR_BR11;
	GPIOA->MODER = (GPIOA->MODER & ~GPIO_MODER_MODER11) | GPIO_MODER_MODER11_0;
	GPIOC->MODER = (GPIOC->MODER & ~GPIO_MODER_MODER5) | GPIO_MODER_MODER5_0;		// LED

	/* 8 MHz HSE -> PLL -> 168 MHz (the most the chip does without
	 * over-drive mode).  APB1 = 42 MHz, APB2 = 84 MHz.  CAN needs the
	 * crystal's accuracy, so there is no HSI fallback */
	RCC->CR |= RCC_CR_HSEON;
	wait_flag(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY);
	FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	RCC->PLLCFGR = (4 << RCC_PLLCFGR_PLLM_Pos) | (168 << RCC_PLLCFGR_PLLN_Pos) | (0 << RCC_PLLCFGR_PLLP_Pos)	// P = /2
			| RCC_PLLCFGR_PLLSRC_HSE | (7 << RCC_PLLCFGR_PLLQ_Pos) | (2 << RCC_PLLCFGR_PLLR_Pos);
	RCC->CR |= RCC_CR_PLLON;
	wait_flag(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY);
	RCC->CFGR = RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2 | RCC_CFGR_SW_PLL;
	wait_flag(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);

	/* Millisecond clock: TIM2 free-running at 2 kHz (84 MHz timer clock,
	 * and the prescaler is only 16 bits), 32-bit counter */
	RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
	(void)RCC->APB1ENR;
	TIM2->PSC = 42000 - 1;
	TIM2->ARR = 0xFFFFFFFFu;
	TIM2->EGR = TIM_EGR_UG;
	TIM2->CR1 = TIM_CR1_CEN;

	/* Independent watchdog, same ~4 s timeout as the application: longer
	 * than the worst-case 128 KB sector erase, which stalls the CPU */
	DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
	IWDG->KR = 0x5555;
	IWDG->PR = 0x3;
	IWDG->RLR = 4000;
	IWDG->KR = 0xAAAA;
	IWDG->KR = 0xCCCC;
}

uint32_t port_millis(void){
	return TIM2->CNT >> 1;
}

void port_watchdog_kick(void){
	IWDG->KR = 0xAAAA;
}

void port_led(int on){
	GPIOC->BSRR = on ? GPIO_BSRR_BS5 : GPIO_BSRR_BR5;
}

void port_get_uid(uint32_t uid[3]){
	memcpy(uid, (const void *)UID_BASE, 12);
}

/* ---- CAN (bxCAN, CAN1 on PB8/PB9) ---- */

static void wait_ms_for(volatile uint32_t *reg, uint32_t mask, uint32_t value, uint32_t ms){
	uint32_t t0 = port_millis();
	while(((*reg & mask) != value) && ((port_millis() - t0) < ms)){}
}

void port_can_init(uint8_t node_id){
	can_node_id = node_id;
	uint32_t rx_id = ((uint32_t)BOOT_CAN_OP_CMD << 7) | node_id;

	GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED8 | GPIO_OSPEEDR_OSPEED9;
	GPIOB->AFR[1] = (GPIOB->AFR[1] & ~0xFFu) | 0x99u;		// AF9 on pins 8 and 9
	GPIOB->MODER = (GPIOB->MODER & ~(GPIO_MODER_MODER8 | GPIO_MODER_MODER9)) | GPIO_MODER_MODER8_1 | GPIO_MODER_MODER9_1;

	RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
	(void)RCC->APB1ENR;
	CAN1->MCR = CAN_MCR_INRQ;								// leave sleep, enter initialisation
	wait_ms_for(&CAN1->MSR, CAN_MSR_INAK, CAN_MSR_INAK, 10);
	/* Automatic bus-off recovery on; automatic retransmission on (NART
	 * clear), so a reply that loses arbitration or hits an error is resent */
	CAN1->MCR = CAN_MCR_INRQ | CAN_MCR_ABOM;
	/* 1 Mbit/s from 42 MHz: prescaler 3, 14 quanta = 1 sync + 11 + 2,
	 * sample point 85.7 % (the application's is 86.7 %) */
	CAN1->BTR = (0u << CAN_BTR_SJW_Pos) | ((2u - 1) << CAN_BTR_TS2_Pos) | ((11u - 1) << CAN_BTR_TS1_Pos) | (3u - 1);

	/* One 32-bit mask filter: exactly this node's BOOT_CMD ID, standard
	 * data frames only */
	CAN1->FMR |= CAN_FMR_FINIT;
	CAN1->FA1R &= ~1u;
	CAN1->FS1R |= 1u;
	CAN1->FM1R &= ~1u;
	CAN1->FFA1R &= ~1u;
	CAN1->sFilterRegister[0].FR1 = rx_id << 21;
	CAN1->sFilterRegister[0].FR2 = (0x7FFu << 21) | 0x6u;
	CAN1->FA1R |= 1u;
	CAN1->FMR &= ~CAN_FMR_FINIT;

	CAN1->MCR &= ~CAN_MCR_INRQ;
	wait_ms_for(&CAN1->MSR, CAN_MSR_INAK, 0, 10);			// needs 11 recessive bits; carry on regardless
}

int port_can_recv(uint8_t *data, uint8_t *len){
	if(!(CAN1->RF0R & CAN_RF0R_FMP0)){return 0;}
	uint32_t n = CAN1->sFIFOMailBox[0].RDTR & CAN_RDT0R_DLC;
	uint32_t lo = CAN1->sFIFOMailBox[0].RDLR, hi = CAN1->sFIFOMailBox[0].RDHR;
	CAN1->RF0R = CAN_RF0R_RFOM0;							// release the mailbox
	if(n > 8){n = 8;}
	memcpy(&data[0], &lo, 4);
	memcpy(&data[4], &hi, 4);
	*len = (uint8_t)n;
	return 1;
}

static void can_tx_drain(uint32_t ms){
	/* Only mailbox 0 is used, so replies go out in order.  If the last
	 * one is still pending after `ms` (nobody acknowledging), drop it */
	wait_ms_for(&CAN1->TSR, CAN_TSR_TME0, CAN_TSR_TME0, ms);
	if(!(CAN1->TSR & CAN_TSR_TME0)){
		CAN1->TSR = CAN_TSR_ABRQ0;
		wait_ms_for(&CAN1->TSR, CAN_TSR_TME0, CAN_TSR_TME0, 5);
	}
}

void port_can_send(const uint8_t *data, uint8_t len){
	uint32_t lo = 0, hi = 0;
	if(len > 8){len = 8;}
	memcpy(&lo, &data[0], (len < 4) ? len : 4);
	if(len > 4){memcpy(&hi, &data[4], len - 4);}
	can_tx_drain(20);
	CAN1->sTxMailBox[0].TDTR = len;
	CAN1->sTxMailBox[0].TDLR = lo;
	CAN1->sTxMailBox[0].TDHR = hi;
	CAN1->sTxMailBox[0].TIR = ((((uint32_t)BOOT_CAN_OP_REPLY << 7) | can_node_id) << 21) | CAN_TI0R_TXRQ;
}

/* ---- Flash ---- */

static const uint32_t sector_start[9] = {
	0x08000000, 0x08004000, 0x08008000, 0x0800C000, 0x08010000, 0x08020000, 0x08040000, 0x08060000, 0x08080000
};
#define SECTOR_MAIN			5
#define SECTOR_STAGING		6
#define FLASH_ERRORS		(FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_SOP)
#define FLASH_PSIZE_32		FLASH_CR_PSIZE_1		// word programming, 2.7-3.6 V

static void flash_unlock(void){
	if(FLASH->CR & FLASH_CR_LOCK){
		FLASH->KEYR = 0x45670123u;
		FLASH->KEYR = 0xCDEF89ABu;
	}
	FLASH->SR = FLASH_ERRORS | FLASH_SR_EOP;
}

static int flash_wait(void){
	while(FLASH->SR & FLASH_SR_BSY){}
	uint32_t errors = FLASH->SR & FLASH_ERRORS;
	FLASH->SR = errors | FLASH_SR_EOP;
	return errors ? -1 : 0;
}

static void flash_done(void){
	/* The flash interface's instruction and data caches don't notice an
	 * erase or program, and everything after this - blank checks, read-back
	 * compares, image CRCs - reads the flash that was just changed.  Reset
	 * them (allowed only while disabled), as ST's HAL does */
	FLASH->CR = FLASH_CR_LOCK;
	FLASH->ACR &= ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
	FLASH->ACR |= FLASH_ACR_ICRST | FLASH_ACR_DCRST;
	FLASH->ACR &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
	FLASH->ACR |= FLASH_ACR_ICEN | FLASH_ACR_DCEN;
}

int port_flash_erase(uint32_t addr, uint32_t len){
	int result = 0;
	flash_unlock();
	for(uint32_t s = 0; (s < 8) && !result; s++){
		if((sector_start[s] >= addr + len) || (sector_start[s + 1] <= addr)){continue;}
		/* Second line of defence behind boot_flash_erase(): only the two
		 * image slots can ever be erased by this code */
		if((s != SECTOR_MAIN) && (s != SECTOR_STAGING)){result = -1; break;}
		IWDG->KR = 0xAAAA;
		FLASH->CR = FLASH_PSIZE_32 | FLASH_CR_SER | (s << FLASH_CR_SNB_Pos);
		FLASH->CR |= FLASH_CR_STRT;
		result = flash_wait();
		IWDG->KR = 0xAAAA;
	}
	flash_done();
	return result;
}

int port_flash_program(uint32_t addr, const uint8_t *data, uint32_t len){
	if((addr < sector_start[SECTOR_MAIN]) || (len > sector_start[SECTOR_STAGING + 1] - sector_start[SECTOR_MAIN])
			|| (addr > sector_start[SECTOR_STAGING + 1] - len) || (addr & 3) || (len & 3)){return -1;}
	int result = 0;
	flash_unlock();
	FLASH->CR = FLASH_PSIZE_32 | FLASH_CR_PG;
	for(uint32_t i = 0; (i < len) && !result; i += 4){
		uint32_t w;
		memcpy(&w, &data[i], 4);
		*(volatile uint32_t *)(addr + i) = w;
		result = flash_wait();
	}
	flash_done();
	return result;
}

/* ---- Reset plumbing ---- */

uint32_t port_req_read(void){
	volatile uint32_t *r = (volatile uint32_t *)BOOT_REQ_ADDR;
	return (r[0] == ~r[1]) ? r[0] : 0;
}

void port_req_write(uint32_t value){
	volatile uint32_t *r = (volatile uint32_t *)BOOT_REQ_ADDR;
	r[0] = value;
	r[1] = ~value;
}

void port_reset(void){
	if(RCC->APB1ENR & RCC_APB1ENR_CAN1EN){can_tx_drain(20);}	// let the last reply out
	NVIC_SystemReset();
	for(;;){}
}

static void __attribute__((naked, noreturn)) start_image(uint32_t sp, uint32_t pc){
	(void)sp; (void)pc;
	__asm volatile("msr msp, r0\n bx r1\n");
}

void port_jump(uint32_t base){
	const uint32_t *vectors = (const uint32_t *)base;
	/* Nothing to undo: this only runs straight out of reset, before
	 * port_init.  The application's SystemInit points VTOR at itself */
	start_image(vectors[0], vectors[1]);
}
