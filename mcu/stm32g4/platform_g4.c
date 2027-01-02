/*
 * platform_g4.c
 *
 * The platform/ interfaces on an STM32G4, written for the kart inverter's
 * set of peripherals: an advanced timer with complementary outputs and
 * hardware break inputs, isolated gate drivers with one enable line, Hall
 * current sensors on three ADCs with comparator trips, a 16-bit SPI angle
 * sensor read in the background, FDCAN, page flash, IWDG.  Register level,
 * no HAL.  Which timer, ADCs, port and pins is the board's choice (board.h);
 * the board's start-up code (board_init.c) has set the peripherals up before
 * any of this is called.
 *
 * NOT RUN ON HARDWARE YET.  The register set-up and the comparator handling
 * follow the board's bring-up firmware, which has.
 */
#include <stdio.h>
#include "g4.h"
#include "board.h"
#include "bootloader_if.h"
#include "platform/pwm.h"
#include "platform/adc.h"
#include "platform/encoder.h"
#include "platform/gate_driver.h"
#include "platform/can_bus.h"
#include "platform/nvm.h"
#include "platform/system.h"

static void gate_arm_tick(void);

/* ---- PWM ---- */
static uint8_t enc_start_dir;		// the count direction (DIR bit) in which the compare event starts an encoder read

void pwm_start(void){
	/* The timer's update event triggers the three ADCs, and the end of their
	 * conversions is the control interrupt.  The repetition counter makes the
	 * update come once per control period of N PWM periods, at one end of the
	 * centre-aligned count: N = 1 is one update per PWM period instead of
	 * the two the bare counter gives.  Loaded by a forced update before the
	 * counter runs */
	int pwm_per_loop = (int)(DT/PWM_PERIOD + 0.5f);
	PWM_TIM->RCR = 2u*(uint32_t)pwm_per_loop - 1u;
	PWM_TIM->EGR = TIM_EGR_UG;
	PWM_TIM->SR = 0;

	ADC_V->CR |= ADC_CR_JADSTART;
	ADC_W->CR |= ADC_CR_JADSTART;
	ADC_U->CR |= ADC_CR_JADSTART;
	PWM_TIM->CR1 |= TIM_CR1_CEN;

	/* Which end of the count the update lands on depends on how the
	 * repetition counter and the counter were started, so look: counting
	 * down straight after an update means it came at the top (the middle of
	 * the low-side on-time), counting up means the bottom.  The encoder read
	 * is then started ENC_LEAD before that end, on the way to it */
	for(uint32_t i = 0; (i < 2000000u) && !(PWM_TIM->SR & TIM_SR_UIF); i++){;}
	int at_top = (PWM_TIM->CR1 & TIM_CR1_DIR) != 0;
	uint32_t lead = (uint32_t)(ENC_LEAD*(float)F_CPU + 0.5f);
	if(lead < 1u){lead = 1u;}
	if(lead > PWM_TIM->ARR - 1u){lead = PWM_TIM->ARR - 1u;}
	enc_start_dir = at_top ? 0 : 1;
	PWM_TIM->CCR4 = at_top ? PWM_TIM->ARR - lead : lead;
	PWM_TIM->SR = 0;
}

void pwm_set_duty(float dtc_u, float dtc_v, float dtc_w){
	/* PWM mode 1, centre-aligned: the high side is on while the count is
	 * below the compare value.  The compare registers are preloaded and take
	 * effect at the next update event */
	float arr = (float)PWM_TIM->ARR;
	PWM_TIM->CCR1 = (uint32_t)(arr*dtc_u + 0.5f);
	PWM_TIM->CCR2 = (uint32_t)(arr*dtc_v + 0.5f);
	PWM_TIM->CCR3 = (uint32_t)(arr*dtc_w + 0.5f);
}

/* ---- ADC ---- */
void adc_sample(AdcSample *sample){
	/* Two injected conversions on each ADC, started together by the timer:
	 * the three phase currents, then reference / bus voltage / (W again).
	 * In the control interrupt they have just finished, since their end is
	 * what raised it.  Polled at start-up (zero_current), this waits for the
	 * next ones; if they never come, the watchdog resets the chip */
	while(!(ADC_U->ISR & ADC_ISR_JEOS)){;}
	for(int i = 0; (i < 40) && !((ADC_V->ISR & ADC_W->ISR) & ADC_ISR_JEOS); i++){;}
	ADC_U->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
	ADC_V->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
	ADC_W->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
	int u = (int)ADC_U->JDR1, v = (int)ADC_V->JDR1;
	if(ISNS_SIGN < 0){u = 4095 - u; v = 4095 - v;}
	sample->i_u = u;
	sample->i_v = v;
	sample->v_bus = (int)ADC_VBUS->JDR2;

	gate_arm_tick();		// the one platform call made every control cycle
}

float adc_current_scale(float i_max){
	(void)i_max;			// one sensor range
	return I_SCALE;
}

/* ---- Encoder ----
 * One 16-bit word per control cycle.  Through the RS-422 link the transfer
 * takes several microseconds, so it is not done inside the control
 * interrupt: a timer compare interrupt starts it ENC_LEAD before the
 * currents are sampled (the sensor latches the angle when chip select
 * falls), it runs by itself, and the control interrupt collects the word.
 * The angle is then ENC_AGE old at the current sample, which the control
 * code corrects with the speed. */
static volatile uint8_t enc_background;		// the compare interrupt starts the reads
static volatile uint8_t enc_started;		// a transfer is under way
static int enc_last;
volatile struct{
	uint32_t not_started;		// control cycles that had to start (and wait for) their own read
	uint32_t timeouts;			// reads that did not finish: the last good value was used
	uint32_t all_ones;			// reads of 0xFFFF in a row: what an unplugged link gives
} enc_stats;

static inline void enc_begin(void){
	pin_write(ENC_CS, 0);
	wait_cycles(F_CPU/2000000u);					// 0.5 us of chip select before the first clock
	*(volatile uint16_t *)&ENC_SPI->DR = ENC_READ_WORD;
}

void g4_encoder_start(void){
	if(!enc_background || enc_started){return;}
	if(((PWM_TIM->CR1 & TIM_CR1_DIR) != 0) != enc_start_dir){return;}	// the compare event of the other half period
	enc_begin();
	enc_started = 1;
}

int encoder_read(void){
	if(!enc_started){
		/* Start-up (ps_warmup), or a start that was missed: read here */
		if(enc_background){enc_stats.not_started++;}
		while(ENC_SPI->SR & SPI_SR_RXNE){(void)ENC_SPI->DR;}
		enc_begin();
	}
	enc_started = 0;
	uint32_t t0 = DWT->CYCCNT;
	while(!(ENC_SPI->SR & SPI_SR_RXNE) && (DWT->CYCCNT - t0 < F_CPU/20000u)){;}	// at most 50 us
	int done = (ENC_SPI->SR & SPI_SR_RXNE) != 0;
	if(done){enc_last = (int)(*(volatile uint16_t *)&ENC_SPI->DR);}
	else{enc_stats.timeouts++;}
	while((ENC_SPI->SR & SPI_SR_BSY) && (DWT->CYCCNT - t0 < F_CPU/20000u)){;}	// last clock edge done before chip select rises
	pin_write(ENC_CS, 1);
	if(done && (enc_last == 0xFFFF)){enc_stats.all_ones++;}
	else if(done){enc_stats.all_ones = 0;}
	return enc_last;
}

/* ---- Gate drivers and hardware trips ----
 * The outputs are on only while the timer's main output enable (MOE) is
 * set.  A break input clears it with no firmware in the path: the drivers'
 * shared fault line and the six phase-current comparators on break 1, the
 * current sensors' own over-current line on break 2, a failed clock or a
 * locked-up processor through the system break.  Nothing sets it again but
 * gate_enable. */
enum{TRIP_NFLT = 1, TRIP_NOCD = 2, TRIP_RDY = 3, TRIP_CLOCK = 4, TRIP_UNKNOWN = 5, TRIP_COMP = 7};	// TRIP_COMP + 0..5: U+ U- V+ V- W+ W-
/* The comparators see the sensors' raw signal, whatever sign the control
 * code gives the currents (ISNS_SIGN): named by direction */
#define TRIP_DIR_POS	((ISNS_SIGN) > 0 ? "out of the inverter" : "into the inverter")
#define TRIP_DIR_NEG	((ISNS_SIGN) > 0 ? "into the inverter" : "out of the inverter")
static const char *const trip_name[] = {"none", "gate driver fault line (nFLT)", "current sensor over-current line (nOCD)",
	"gate driver supply not ready (RDY)", "clock failure or processor lock-up", "outputs found off, cause not identified", "",
	"phase U over-current", "phase U over-current", "phase V over-current",
	"phase V over-current", "phase W over-current", "phase W over-current"};
static volatile uint8_t gd_armed, gd_arm_wait, gd_trip, gd_trip_report;

/* COMP1, 2, 3, 4, 5, 7 = U+, U-, V+, V-, W+, W-, as bits 0..5, a set bit
 * meaning "past the level".  CSR.VALUE is the raw comparison, taken before
 * the polarity bit that the break input sees, so the negative ones are
 * inverted here again (found on the board: the bring-up firmware first
 * reported them the wrong way round) */
#define COMPS_NEG	0x2Au			// U-, V-, W-
static uint32_t comps_now(void){
	return (((COMP1->CSR >> COMP_CSR_VALUE_Pos) & 1u) | ((COMP2->CSR >> COMP_CSR_VALUE_Pos) & 1u) << 1
		| ((COMP3->CSR >> COMP_CSR_VALUE_Pos) & 1u) << 2 | ((COMP4->CSR >> COMP_CSR_VALUE_Pos) & 1u) << 3
		| ((COMP5->CSR >> COMP_CSR_VALUE_Pos) & 1u) << 4 | ((COMP7->CSR >> COMP_CSR_VALUE_Pos) & 1u) << 5) ^ COMPS_NEG;
}
/* A current that creeps up to the level with noise on it makes a comparator
 * chatter: the first pulse stops the PWM and can be over before anything
 * looks.  So gate_enable lets each comparator raise one interrupt, which
 * only remembers it and masks itself again (as the bring-up firmware does
 * since its version 5: without this a short trip had no name) */
#define COMP_L1		((3u << 21) | (7u << 29))		// EXTI lines 21, 22, 29, 30, 31 = COMP1-5
#define COMP_L2		(1u << 1)						// line 33 = COMP7
static volatile uint32_t comp_seen;
static uint32_t comps_latched(void){
	/* crossings (either edge) waiting in the EXTI block */
	uint32_t a = EXTI->PR1, b = EXTI->PR2;
	return ((a >> 21) & 3u) | ((a >> 29) & 7u) << 2 | ((b >> 1) & 1u) << 5;
}
void g4_comp_irq(void){
	uint32_t a = EXTI->PR1 & EXTI->IMR1 & COMP_L1, b = EXTI->PR2 & EXTI->IMR2 & COMP_L2;
	comp_seen |= comps_latched();
	EXTI->IMR1 &= ~a;
	EXTI->IMR2 &= ~b;
	EXTI->PR1 = a;
	EXTI->PR2 = b;
}
static uint32_t comps_enabled(void){
	uint32_t af = PWM_TIM->AF1;
	return ((af & TIM1_AF1_BKCMP1E) ? 1u : 0) | ((af & TIM1_AF1_BKCMP2E) ? 2u : 0) | ((af & TIM1_AF1_BKCMP3E) ? 4u : 0)
		| ((af & TIM1_AF1_BKCMP4E) ? 8u : 0) | ((af & TIM1_AF1_BKCMP5E) ? 16u : 0) | ((af & TIM1_AF1_BKCMP7E) ? 32u : 0);
}
static void latches_clear(void){
	/* Called from the control interrupt, which shares its priority with the
	 * comparator interrupts: none of them can run in the middle of this */
	EXTI->PR1 = (1u << 2) | COMP_L1;
	EXTI->PR2 = COMP_L2;
	comp_seen = 0;
	EXTI->IMR1 |= COMP_L1;
	EXTI->IMR2 |= COMP_L2;
}

static int trip_cause(void){
	uint32_t sr = PWM_TIM->SR;
	uint32_t comp = comps_now() & comps_enabled();
	if(!comp){comp = (comp_seen | comps_latched()) & comps_enabled();}		// already back inside its level
	if(sr & TIM_SR_SBIF){return TRIP_CLOCK;}
	if((sr & TIM_SR_BIF) && !pin_read(GD_NFLT)){return TRIP_NFLT;}
	if((sr & TIM_SR_BIF) && comp){return TRIP_COMP + (int)__builtin_ctz(comp);}
	if((sr & TIM_SR_BIF) && (EXTI->PR1 & (1u << 2))){return TRIP_NFLT;}
	if(sr & TIM_SR_B2IF){return TRIP_NOCD;}
	return TRIP_UNKNOWN;
}

static void trip(int cause){
	fault_shutdown();
	gd_armed = 0;
	gd_arm_wait = 0;
	gd_trip = (uint8_t)cause;
	gd_trip_report = 1;
}

static int supplies_ready(void){
#ifdef LOGIC_BOARD_ALONE
	return 1;
#else
	return pin_read(GD_RDY);
#endif
}

void gate_driver_setup(float i_max){
	(void)i_max;			// nothing to configure: the trip levels are fixed (I_TRIP, set at start-up)
	pin_write(GD_EN, 0);
}

void gate_driver_setup_finish(void){
	uint32_t comp = comps_now();
	printf("Gate drivers: RDY %d  nFLT %d  nOCD %d   current comparators past their level: %s%s%s%s%s%s%s\r\n",
		pin_read(GD_RDY), pin_read(GD_NFLT), pin_read(ISNS_NOCD),
		comp ? "" : "none", (comp & 1u) ? "U+ " : "", (comp & 2u) ? "U- " : "", (comp & 4u) ? "V+ " : "",
		(comp & 8u) ? "V- " : "", (comp & 16u) ? "W+ " : "", (comp & 32u) ? "W- " : "");
#ifdef LOGIC_BOARD_ALONE
	printf("!!! LOGIC_BOARD_ALONE build: negative current trips and the driver supply check are OFF - not for a power stage !!!\r\n");
#endif
	if(enc_stats.all_ones){printf("!!! Encoder reads 0xFFFF: nothing answering on the encoder link !!!\r\n");}
}

void gate_enable(void){
	/* The drivers come out of reset first; the outputs follow two control
	 * cycles later (gate_arm_tick), when the fault line has had time to
	 * release */
	gd_trip = 0;
	gd_trip_report = 0;
	latches_clear();
	pin_write(GD_EN, 1);
	gd_arm_wait = 2;
}

static void gate_arm_tick(void){
	if(!gd_arm_wait || --gd_arm_wait){return;}
	if(!supplies_ready()){trip(TRIP_RDY); return;}
	PWM_TIM->SR = ~(TIM_SR_BIF | TIM_SR_B2IF | TIM_SR_SBIF);
	PWM_TIM->BDTR |= TIM_BDTR_MOE;		// does not stick if a break input is still active: gate_driver_tripped then names it
	gd_armed = 1;
}

void gate_disable(void){
	PWM_TIM->BDTR &= ~TIM_BDTR_MOE;
	pin_write(GD_EN, 0);
	gd_armed = 0;
	gd_arm_wait = 0;
}

int gate_driver_tripped(void){
	if(gd_armed){
		if(!(PWM_TIM->BDTR & TIM_BDTR_MOE)){trip(trip_cause());}
		else if(!supplies_ready()){trip(TRIP_RDY);}
	}
	return gd_trip;
}

void gate_driver_poll_faults(void){
	if(gd_trip_report){
		gd_trip_report = 0;
		const char *dir = (gd_trip < TRIP_COMP) ? "" : (((gd_trip - TRIP_COMP) & 1) ? TRIP_DIR_NEG : TRIP_DIR_POS);
		printf("  Power stage trip %d: %s%s%s\r\n", gd_trip, trip_name[gd_trip], *dir ? ", current " : "", dir);
	}
}

void fault_shutdown(void){
	/* Register writes only: drivers held in reset, timer outputs off */
	pin_write(GD_EN, 0);
	PWM_TIM->BDTR &= ~TIM_BDTR_MOE;
}

/* ---- CAN ----
 * Classic frames at 1 Mbit/s from the 80 MHz kernel clock.  The message RAM
 * layout is fixed on the G4 (word offsets below) */
#define CAN_RAM			((volatile uint32_t *)SRAMCAN_BASE)
#define CAN_RAM_STDF	0u			// 28 standard filters of 1 word
#define CAN_RAM_RXF0	44u			// 3 elements of 18 words
#define CAN_RAM_TXF		158u		// 3 elements of 18 words
#define CAN_RAM_WORDS	212u

void can_bus_init(int node_id){
	CAN_FD->CCCR |= FDCAN_CCCR_INIT;
	for(uint32_t i = 0; (i < 100000u) && !(CAN_FD->CCCR & FDCAN_CCCR_INIT); i++){;}
	CAN_FD->CCCR = FDCAN_CCCR_INIT | FDCAN_CCCR_CCE;
	for(uint32_t i = 0; i < CAN_RAM_WORDS; i++){CAN_RAM[i] = 0;}

	/* 80 time quanta per bit, sample point 80 % */
	CAN_FD->NBTP = (15u << FDCAN_NBTP_NSJW_Pos) | (0u << FDCAN_NBTP_NBRP_Pos) | (62u << FDCAN_NBTP_NTSEG1_Pos) | (15u << FDCAN_NBTP_NTSEG2_Pos);

	/* One filter: standard IDs whose low 7 bits are node_id (any opcode)
	 * into FIFO 0.  Everything else - other standard IDs, extended and
	 * remote frames - is rejected */
	CAN_RAM[CAN_RAM_STDF] = (2u << 30) | (1u << 27) | ((uint32_t)node_id << 16) | 0x7Fu;	// classic filter, store in FIFO 0, ID, mask
	CAN_FD->RXGFC = (1u << FDCAN_RXGFC_LSS_Pos) | (2u << FDCAN_RXGFC_ANFS_Pos) | (2u << FDCAN_RXGFC_ANFE_Pos) | FDCAN_RXGFC_RRFS | FDCAN_RXGFC_RRFE;
	CAN_FD->TXBC = 0;				// transmit buffers as a FIFO
	CAN_FD->IE = 0;					// polled
	CAN_FD->IR = 0xFFFFFFFFu;
	pin_write(CAN_STB, 0);			// transceiver out of standby
	CAN_FD->CCCR &= ~FDCAN_CCCR_INIT;
}

int can_bus_poll(CanFrame *frame){
	if(!(CAN_FD->RXF0S & FDCAN_RXF0S_F0FL)){return 0;}
	uint32_t gi = (CAN_FD->RXF0S & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
	volatile uint32_t *e = CAN_RAM + CAN_RAM_RXF0 + 18u*gi;
	uint32_t dlc = (e[1] >> 16) & 15u;
	frame->id = (e[0] >> 18) & 0x7FFu;
	frame->len = (uint8_t)(dlc > CAN_FRAME_MAX ? CAN_FRAME_MAX : dlc);
	uint32_t w0 = e[2], w1 = e[3];
	for(int i = 0; i < 4; i++){
		frame->data[i] = (uint8_t)(w0 >> (8*i));
		frame->data[4 + i] = (uint8_t)(w1 >> (8*i));
	}
	CAN_FD->RXF0A = gi;
	return 1;
}

void can_bus_send(const CanFrame *frame){
	if(CAN_FD->TXFQS & FDCAN_TXFQS_TFQF){return;}		// queue full: dropped, as on the F4 with its mailboxes full
	uint32_t pi = (CAN_FD->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
	volatile uint32_t *e = CAN_RAM + CAN_RAM_TXF + 18u*pi;
	uint32_t w0 = 0, w1 = 0;
	for(int i = 0; i < 4; i++){
		w0 |= (uint32_t)frame->data[i] << (8*i);
		w1 |= (uint32_t)frame->data[4 + i] << (8*i);
	}
	e[0] = (frame->id & 0x7FFu) << 18;
	e[1] = (uint32_t)(frame->len > 8 ? 8 : frame->len) << 16;
	e[2] = w0;
	e[3] = w1;
	CAN_FD->TXBAR = 1u << pi;
}

void can_bus_errors(uint32_t *tec, uint32_t *rec, uint32_t *lec){
	uint32_t ecr = CAN_FD->ECR;
	*tec = (ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos;
	*rec = (ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos;
	*lec = CAN_FD->PSR & FDCAN_PSR_LEC;		// 7 = no change since the last read
}

/* ---- Config storage ----
 * Two 4 KB slots in bank 1 (the board's flash_map.h).  A page is 2 KB with
 * the flash in its two-bank arrangement (as delivered), 4 KB in one bank */
static const uint32_t slot_addr[2] = {BOOT_CONFIG_A, BOOT_CONFIG_B};

const uint32_t *nvm_config(int slot){return (const uint32_t *)slot_addr[slot];}
const uint32_t *nvm_old_config(int slot){(void)slot; return NULL;}

static int flash_wait(void){
	while(FLASH->SR & FLASH_SR_BSY){;}
	uint32_t err = FLASH->SR & (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_SIZERR
		| FLASH_SR_PGSERR | FLASH_SR_MISERR | FLASH_SR_FASTERR);
	FLASH->SR = err | FLASH_SR_EOP;
	return err == 0;
}

int nvm_config_write(int slot, const uint32_t *words, int n){
	/* Each page erase stalls the CPU for about 25 ms */
	uint32_t base = slot_addr[slot];
	uint32_t page_size = (FLASH->OPTR & FLASH_OPTR_DBANK) ? 0x800u : 0x1000u;
	int ok = 1;
	if((uint32_t)n*4u > BOOT_CONFIG_SIZE){return 0;}
	if(FLASH->CR & FLASH_CR_LOCK){
		FLASH->KEYR = 0x45670123u;
		FLASH->KEYR = 0xCDEF89ABu;
	}
	(void)flash_wait();				// clears anything left over
	for(uint32_t a = base; ok && (a < base + BOOT_CONFIG_SIZE); a += page_size){
		uint32_t page = (a - 0x08000000u)/page_size;
		FLASH->CR = FLASH_CR_PER | (page << FLASH_CR_PNB_Pos);
		FLASH->CR |= FLASH_CR_STRT;
		ok &= flash_wait();
		FLASH->CR = 0;
	}
	/* The caches may hold what the pages used to */
	FLASH->ACR &= ~(FLASH_ACR_ICEN | FLASH_ACR_DCEN);
	FLASH->ACR |= FLASH_ACR_ICRST | FLASH_ACR_DCRST;
	FLASH->ACR &= ~(FLASH_ACR_ICRST | FLASH_ACR_DCRST);
	FLASH->ACR |= FLASH_ACR_ICEN | FLASH_ACR_DCEN;
	/* Programmed 64 bits at a time: two word writes, low word first */
	FLASH->CR = FLASH_CR_PG;
	for(int i = 0; ok && (i < n); i += 2){
		volatile uint32_t *p = (volatile uint32_t *)(base + 4u*(uint32_t)i);
		p[0] = words[i];
		p[1] = (i + 1 < n) ? words[i + 1] : 0xFFFFFFFFu;
		ok &= flash_wait();
	}
	FLASH->CR = FLASH_CR_LOCK;
	return ok;
}

/* ---- System ---- */
void watchdog_kick(void){IWDG->KR = 0xAAAA;}

int system_reset_was_watchdog(void){
	int watchdog = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0;
	RCC->CSR |= RCC_CSR_RMVF;
	return watchdog;
}

void delay_ms(uint32_t ms){
	uint32_t t0 = g4_ms;
	while(g4_ms - t0 <= ms){;}
}

void system_start(void){
	/* The control interrupt (end of the ADC conversions) and the encoder
	 * start share the top priority; the console is below them */
	NVIC_SetPriority(ADC1_2_IRQn, 0);
	NVIC_SetPriority(TIM8_CC_IRQn, 0);
	NVIC_SetPriority(USART2_IRQn, 3);
	NVIC_SetPriority(COMP1_2_3_IRQn, 0);
	NVIC_SetPriority(COMP4_5_6_IRQn, 0);
	NVIC_SetPriority(COMP7_IRQn, 0);
	NVIC_EnableIRQ(COMP1_2_3_IRQn);
	NVIC_EnableIRQ(COMP4_5_6_IRQn);
	NVIC_EnableIRQ(COMP7_IRQn);
	enc_background = 1;
	PWM_TIM->SR = ~TIM_SR_CC4IF;
	PWM_TIM->DIER |= TIM_DIER_CC4IE;
	ADC_U->IER = ADC_IER_JEOSIE;
	USART2->CR1 |= USART_CR1_RXNEIE;
	NVIC_EnableIRQ(USART2_IRQn);
	NVIC_EnableIRQ(TIM8_CC_IRQn);
	NVIC_EnableIRQ(ADC1_2_IRQn);
}

void system_enter_bootloader(void){
	/* With no bootloader installed this is just a restart: the stub at the
	 * start of flash runs the application again */
	__disable_irq();
	fault_shutdown();
	volatile uint32_t *request = (volatile uint32_t *)BOOT_REQ_ADDR;
	request[0] = BOOT_REQ_STAY;
	request[1] = ~BOOT_REQ_STAY;
	NVIC_SystemReset();
}

uint32_t system_uid(int word){return ((const uint32_t *)UID_BASE)[word];}

uint32_t system_bootloader_version(void){
	const boot_image_header_t *bl = (const boot_image_header_t *)(BOOT_BL_BASE + BOOT_HDR_OFFSET);
	return (bl->magic == BOOT_HDR_MAGIC) ? bl->version.u : 0;
}

void led_set(int on){pin_write(LED, on);}
