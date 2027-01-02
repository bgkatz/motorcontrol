/*
 * platform_f4.c
 *
 * The platform/ interfaces on an STM32F4 with a DRV8323 gate driver: TIM PWM
 * with compare writes, triple injected simultaneous ADC, a 16-bit SPI
 * encoder, bxCAN, sector flash, IWDG.  Which timer, ADCs, SPI ports and pins
 * is the board's choice (board.h); the peripherals themselves are set up by
 * the board's CubeMX code before any of this is called.
 */
#include <stdio.h>
#include <string.h>
#include "main.h"
#include "adc.h"
#include "can.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "stm32f4xx_flash.h"
#include "board.h"
#include "bootloader_if.h"
#include "drv8323.h"
#include "platform/pwm.h"
#include "platform/adc.h"
#include "platform/encoder.h"
#include "platform/gate_driver.h"
#include "platform/can_bus.h"
#include "platform/nvm.h"
#include "platform/system.h"

static DRVStruct drv;
static int csa_gain_set;		// the amplifier gain code gate_driver_setup wrote

#ifdef ADC_DIAG
/* Bench diagnostic (make EXTRA_DEFS=-DADC_DIAG), driven from a debugger by
 * writing this struct.  See adc_sample and pwm_set_duty */
#define DIAG_STEPS	12
#define DIAG_HOLD	16000		// control cycles per step; the second half is averaged
volatile struct{
	uint32_t at_overflow, at_underflow;		// control interrupts entered with the PWM counter counting down / up
	uint32_t software_start;				// 1: sample again from the interrupt and use that
	uint32_t delay_loops;					// busy-wait iterations before that sample
	uint32_t hw_i_u, hw_i_v;				// the hardware-triggered counts of the same cycle
	/* Open-loop voltage sweep.  Setting v_mode takes the PWM away from the
	 * control code until the next reset: all three phases sit at duty v_mid
	 * (no voltage across the motor) and, after sweep_go is set, step through
	 * DIAG_STEPS voltage angles 30 degrees apart with duty amplitude v_amp
	 * (phase voltage amplitude = v_amp * bus voltage) */
	uint32_t v_mode;
	float v_amp, v_mid;
	uint32_t sweep_go;
	uint32_t step;							// DIAG_STEPS when the sweep is done
	uint32_t cycle;
	float dtc[3];							// the duties applied now
	int32_t sum_u[DIAG_STEPS], sum_v[DIAG_STEPS], sum_vbus[DIAG_STEPS];	// sums of DIAG_HOLD/2 raw samples
	uint16_t min_u[DIAG_STEPS], max_u[DIAG_STEPS], min_v[DIAG_STEPS], max_v[DIAG_STEPS];
} adc_diag;

static const float diag_cos[DIAG_STEPS] = {1.0f, 0.8660254f, 0.5f, 0.0f, -0.5f, -0.8660254f, -1.0f, -0.8660254f, -0.5f, 0.0f, 0.5f, 0.8660254f};

static void diag_sweep(const AdcSample *sample){
	float amp = adc_diag.v_amp, mid = adc_diag.v_mid;
	if(!(amp >= 0.0f) || (amp > 0.25f)){amp = 0.0f;}			// also catches NaN
	if(!(mid >= 0.25f) || (mid > 0.7f)){mid = 0.47f;}
	uint32_t k = adc_diag.step;
	if(adc_diag.sweep_go && (k < DIAG_STEPS)){
		if(adc_diag.cycle == 0){
			adc_diag.sum_u[k] = 0; adc_diag.sum_v[k] = 0; adc_diag.sum_vbus[k] = 0;
			adc_diag.min_u[k] = 0xFFFF; adc_diag.max_u[k] = 0; adc_diag.min_v[k] = 0xFFFF; adc_diag.max_v[k] = 0;
		}
		if(adc_diag.cycle >= DIAG_HOLD/2){
			adc_diag.sum_u[k] += sample->i_u; adc_diag.sum_v[k] += sample->i_v; adc_diag.sum_vbus[k] += sample->v_bus;
			if(sample->i_u < adc_diag.min_u[k]){adc_diag.min_u[k] = sample->i_u;}
			if(sample->i_u > adc_diag.max_u[k]){adc_diag.max_u[k] = sample->i_u;}
			if(sample->i_v < adc_diag.min_v[k]){adc_diag.min_v[k] = sample->i_v;}
			if(sample->i_v > adc_diag.max_v[k]){adc_diag.max_v[k] = sample->i_v;}
		}
		adc_diag.dtc[0] = mid + amp*diag_cos[k];					// angle k*30 degrees
		adc_diag.dtc[1] = mid + amp*diag_cos[(k + 8) % DIAG_STEPS];	// -120 degrees
		adc_diag.dtc[2] = mid + amp*diag_cos[(k + 4) % DIAG_STEPS];	// +120 degrees
		if(++adc_diag.cycle >= DIAG_HOLD){adc_diag.cycle = 0; adc_diag.step = k + 1;}
	}
	else{
		adc_diag.dtc[0] = mid; adc_diag.dtc[1] = mid; adc_diag.dtc[2] = mid;
		if(!adc_diag.sweep_go){adc_diag.step = 0; adc_diag.cycle = 0;}	// clearing sweep_go re-arms
	}
}
#endif

/* ---- PWM ---- */
void pwm_start(void){
	/* Turn on ADCs.  Injected conversions on all three are triggered by the
	 * PWM timer update event (triple injected simultaneous mode) */
	HAL_ADCEx_InjectedStart(&hadc2);
	HAL_ADCEx_InjectedStart(&hadc3);
	HAL_ADCEx_InjectedStart(&hadc1);	// master last: arms the TIM1 TRGO trigger

	/* A control period of N PWM periods (a build with a longer DT): the
	 * repetition counter makes the timer's update event - the control
	 * interrupt and the ADC trigger - come every Nth PWM period.  The PWM
	 * frequency does not change.  Loaded by a forced update, before the
	 * counter and the interrupt are on */
	int pwm_per_loop = (int)(DT/PWM_PERIOD + 0.5f);
	if(pwm_per_loop != 1){
		TIM_PWM_INSTANCE->RCR = 2*pwm_per_loop - 1;	// center-aligned: two counter turns per PWM period
		TIM_PWM_INSTANCE->EGR = TIM_EGR_UG;
		TIM_PWM_INSTANCE->SR = 0;
	}

	HAL_TIM_PWM_Start(&TIM_PWM, TIM_CH_U);
	HAL_TIM_PWM_Start(&TIM_PWM, TIM_CH_V);
	HAL_TIM_PWM_Start(&TIM_PWM, TIM_CH_W);
}

void pwm_set_duty(float dtc_u, float dtc_v, float dtc_w){
#ifdef ADC_DIAG
	if(adc_diag.v_mode){dtc_u = adc_diag.dtc[0]; dtc_v = adc_diag.dtc[1]; dtc_w = adc_diag.dtc[2];}
#endif
	/* Invert duty cycle if that's how hardware is configured */
	if(INVERT_DTC){
		dtc_u = 1.0f - dtc_u;
		dtc_v = 1.0f - dtc_v;
		dtc_w = 1.0f - dtc_w;
	}
	__HAL_TIM_SET_COMPARE(&TIM_PWM, TIM_CH_U, ((TIM_PWM.Instance->ARR))*dtc_u);
	__HAL_TIM_SET_COMPARE(&TIM_PWM, TIM_CH_V, ((TIM_PWM.Instance->ARR))*dtc_v);
	__HAL_TIM_SET_COMPARE(&TIM_PWM, TIM_CH_W, ((TIM_PWM.Instance->ARR))*dtc_w);
}

/* ---- ADC ---- */
void adc_sample(AdcSample *sample){
	/* The conversions are hardware-triggered by the PWM timer update event,
	 * in the middle of the low-side conduction window - the same event that
	 * runs the control interrupt.  They finish within a microsecond of the
	 * interrupt starting, so just wait.  If they never finish (ADC or trigger
	 * misconfiguration), the watchdog resets the chip. */
	while(!__HAL_ADC_GET_FLAG(&ADC_CH_MAIN, ADC_FLAG_JEOC)){;}
	__HAL_ADC_CLEAR_FLAG(&ADC_CH_MAIN, ADC_FLAG_JEOC);
#ifdef ADC_DIAG
	/* Bench diagnostic (make EXTRA_DEFS=-DADC_DIAG), driven from a debugger:
	 * counts which end of the PWM counter the interrupt runs at, and can
	 * replace the hardware-triggered sample with one started here, a
	 * settable delay later - which walks the sampling instant through the
	 * PWM cycle to see where in it the amplifier outputs are valid */
	if(TIM_PWM_INSTANCE->CR1 & TIM_CR1_DIR){adc_diag.at_overflow++;}
	else{adc_diag.at_underflow++;}
	adc_diag.hw_i_u = ADC_CH_IA.Instance->JDR1;
	adc_diag.hw_i_v = ADC_CH_IB.Instance->JDR1;
	if(adc_diag.software_start){
		for(volatile uint32_t i = 0; i < adc_diag.delay_loops; i++){;}
		ADC_CH_MAIN.Instance->CR2 |= ADC_CR2_JSWSTART;
		while(!__HAL_ADC_GET_FLAG(&ADC_CH_MAIN, ADC_FLAG_JEOC)){;}
		__HAL_ADC_CLEAR_FLAG(&ADC_CH_MAIN, ADC_FLAG_JEOC);
	}
#endif
	sample->i_u = ADC_CH_IA.Instance->JDR1;
	sample->i_v = ADC_CH_IB.Instance->JDR1;
	sample->v_bus = ADC_CH_VBUS.Instance->JDR1;
#ifdef ADC_DIAG
	static int v_mode_latched;
	if(adc_diag.v_mode){v_mode_latched = 1;}
	adc_diag.v_mode = v_mode_latched;			// stays on until a reset
	if(v_mode_latched){diag_sweep(sample);}
#endif
}

float adc_current_scale(float i_max){
	/* Matches the amplifier gain chosen in gate_driver_setup */
	if(i_max <= 40.0f){return I_SCALE;}
	return 2.0f*I_SCALE;
}

/* ---- Encoder ---- */
#define ENC_SPI_WAIT	2000	// polls before giving up on the encoder (well over a millisecond's worth of bus time)
static inline void gpio_low(GPIO_TypeDef *port, uint16_t pin){port->BSRR = (uint32_t)pin << 16;}
static inline void gpio_high(GPIO_TypeDef *port, uint16_t pin){port->BSRR = pin;}

int encoder_read(void){
	/* One 16-bit word, straight on the registers: this runs in every control
	 * interrupt, and HAL_SPI_TransmitReceive spent about 3 us of locking,
	 * state and timeout bookkeeping on a 0.7 us transfer (measured).  The
	 * waits are bounded so a dead bus cannot hold the interrupt: 0 comes
	 * back, as it did from the HAL call on a timeout */
	SPI_TypeDef *spi = ENC_SPI.Instance;
	int word = 0;
	if(!(spi->CR1 & SPI_CR1_SPE)){spi->CR1 |= SPI_CR1_SPE;}		// the HAL enables the peripheral only in its own transfers
	while(spi->SR & SPI_SR_RXNE){(void)spi->DR;}					// nothing stale
	gpio_low(ENC_CS);
	spi->DR = ENC_READ_WORD;
	for(int i = 0; i < ENC_SPI_WAIT; i++){
		if(spi->SR & SPI_SR_RXNE){word = (int)(spi->DR & 0xFFFF); break;}
	}
	for(int i = 0; (i < ENC_SPI_WAIT) && (spi->SR & SPI_SR_BSY); i++){}	// last clock edge done before CS rises
	gpio_high(ENC_CS);
	return word;
}

/* ---- DRV8323 gate driver ---- */
uint16_t drv_spi_transfer(uint16_t val){
	union{uint8_t buff[2]; uint16_t word;} tx, rx;
	tx.word = val;
	rx.word = 0;
	HAL_GPIO_WritePin(DRV_CS, GPIO_PIN_RESET ); 	// CS low
	HAL_SPI_TransmitReceive(&DRV_SPI, tx.buff, rx.buff, 1, 100);
	while( DRV_SPI.State == HAL_SPI_STATE_BUSY );  					// wait for transmission complete
	HAL_GPIO_WritePin(DRV_CS, GPIO_PIN_SET ); 	// CS high
	return rx.word;
}

void gate_driver_setup(float i_max){
	HAL_GPIO_WritePin(DRV_CS, GPIO_PIN_SET ); 	// CS high
	HAL_GPIO_WritePin(ENABLE_PIN, GPIO_PIN_SET );
	HAL_Delay(1);
	//drv_calibrate(drv);
	HAL_Delay(1);
	drv_write_DCR(drv, 0x0, DIS_GDF_EN, 0x0, PWM_MODE_3X, 0x0, 0x0, 0x0, 0x0, 0x1);
	HAL_Delay(1);
	int CSA_GAIN;
	if(i_max <= 40.0f){CSA_GAIN = CSA_GAIN_40;}	// Up to 40A use 40X amplifier gain
	else{CSA_GAIN = CSA_GAIN_20;}					// From 40-60A use 20X amplifier gain.  (Make this generic in the future)
	drv_write_CSACR(drv, 0x0, 0x1, 0x0, CSA_GAIN_40, 0x0, 0x1, 0x1, 0x1, SEN_LVL_0_25);
	HAL_Delay(1);
	drv_write_CSACR(drv, 0x0, 0x1, 0x0, CSA_GAIN, 0x1, 0x0, 0x0, 0x0, SEN_LVL_0_25);
	csa_gain_set = CSA_GAIN;
	HAL_Delay(1);
}

void gate_driver_setup_finish(void){
	drv_write_OCPCR(drv, TRETRY_50US, DEADTIME_50NS, OCP_RETRY, OCP_DEG_8US, VDS_LVL_0_45);
	HAL_Delay(1);
	drv_disable_gd(drv);

	/* Read the settings back.  The current scale assumes the amplifier gain
	 * written above, and the chip powers up at 20x: if a write did not take,
	 * every current the firmware measures is off by the ratio, limits and
	 * fault thresholds included.  Nothing else would show it */
	uint16_t dcr = drv_read_register(drv, DCR) & 0x7FF;
	uint16_t hsr = drv_read_register(drv, HSR) & 0x7FF;
	uint16_t lsr = drv_read_register(drv, LSR) & 0x7FF;
	uint16_t ocpcr = drv_read_register(drv, OCPCR) & 0x7FF;
	uint16_t csacr = drv_read_register(drv, CSACR) & 0x7FF;
	int gain = (csacr >> 6) & 0x3;
	printf("DRV8323 DCR: %03X  HSR: %03X  LSR: %03X  OCPCR: %03X  CSACR: %03X  CSA gain: %dx\r\n", dcr, hsr, lsr, ocpcr, csacr, 5 << gain);
	if(gain != csa_gain_set){printf("!!! DRV8323 current sense gain is %dx, expected %dx - measured currents are wrong !!!\r\n", 5 << gain, 5 << csa_gain_set);}
}

void gate_enable(void){drv_enable_gd(drv);}
void gate_disable(void){drv_disable_gd(drv);}
int gate_driver_tripped(void){return 0;}		// the DRV8323's faults are only read and printed (gate_driver_poll_faults)

void gate_driver_poll_faults(void){
	/* The SPI reads happen with the commutation interrupt masked, so they
	 * can't collide with the gate enable/disable SPI writes done on state
	 * transitions.  Printing happens after the interrupt is re-enabled, since
	 * it's slow. */
	HAL_NVIC_DisableIRQ(PWM_ISR);
	uint16_t drv_fsr1 = drv_read_FSR1(drv);
	uint16_t drv_fsr2 = drv_read_FSR2(drv);
	HAL_NVIC_EnableIRQ(PWM_ISR);
	drv_print_fault_codes(drv_fsr1, drv_fsr2);
}

void fault_shutdown(void){
	/* Called from fault handlers and Error_Handler: get the power stage into a
	 * safe state using only register writes.  The DRV8323 enable pin is pulled
	 * low by GPIO (not SPI - the SPI bus may be wedged or the fault may have
	 * happened mid-transaction), which puts it to sleep and turns off all six
	 * FETs.  PWM outputs are also disabled at the timer.  The watchdog will
	 * eventually reset the chip. */
	HAL_GPIO_WritePin(ENABLE_PIN, GPIO_PIN_RESET);
	TIM_PWM_INSTANCE->BDTR &= ~TIM_BDTR_MOE;
}

/* ---- CAN ---- */
void can_bus_init(int node_id){
	CAN_FilterTypeDef filter = {0};
	filter.FilterFIFOAssignment=CAN_FILTER_FIFO0; 	// set fifo assignment
	filter.FilterIdHigh=node_id<<5; 				// standard CAN ID, in FxR1[15:5]
	filter.FilterIdLow=0x0;						// IDE = 0 (standard frame), RTR = 0 (data frame)
	filter.FilterMaskIdHigh=0x7F<<5;				// match the 7 node ID bits, accept any of the 16 opcode blocks
	filter.FilterMaskIdLow=0x6;					// match the IDE and RTR bits
	filter.FilterMode = CAN_FILTERMODE_IDMASK;
	filter.FilterScale=CAN_FILTERSCALE_32BIT;
	filter.FilterActivation=ENABLE;
	HAL_CAN_ConfigFilter(&CAN_H, &filter);
	HAL_CAN_Start(&CAN_H);
}

int can_bus_poll(CanFrame *frame){
	CAN_RxHeaderTypeDef header;
	if(HAL_CAN_GetRxMessage(&CAN_H, CAN_RX_FIFO0, &header, frame->data) != HAL_OK){return 0;}
	frame->id = header.StdId;
	frame->len = header.DLC;
	return 1;
}

void can_bus_send(const CanFrame *frame){
	CAN_TxHeaderTypeDef header;
	uint32_t mailbox;
	header.StdId = frame->id;
	header.ExtId = 0;
	header.IDE = CAN_ID_STD; 		// set identifier to standard
	header.RTR = CAN_RTR_DATA; 		// data frame
	header.DLC = frame->len;
	header.TransmitGlobalTime = DISABLE;
	HAL_CAN_AddTxMessage(&CAN_H, &header, (uint8_t *)frame->data, &mailbox);
}

void can_bus_errors(uint32_t *tec, uint32_t *rec, uint32_t *lec){
	/* Straight from the error status register */
	uint32_t esr = CAN_H.Instance->ESR;
	*tec = (esr >> 16) & 0xFF;
	*rec = (esr >> 24) & 0xFF;
	*lec = (esr >> 4) & 0x7;
}

/* ---- Config storage ----
 * Sectors 2 and 3 (16 KB each), between the CAN bootloader and the image
 * slots - see the board's port_map.h for the whole flash map */
static const uint32_t sector_addr[2] = {BOOT_CONFIG_A, BOOT_CONFIG_B};
static const uint16_t sector_id[2]   = {FLASH_Sector_2, FLASH_Sector_3};

/* Where the config lived before the bootloader existed: sectors 6 and 7.
 * Only ever read, to import it once.  Sector 6 is now the staging slot for
 * firmware updates, so it may hold firmware instead */
static const uint32_t old_sector_addr[2] = {BOOT_CONFIG_OLD_A, BOOT_CONFIG_OLD_B};

const uint32_t *nvm_config(int slot){return (const uint32_t *)sector_addr[slot];}
const uint32_t *nvm_old_config(int slot){return (const uint32_t *)old_sector_addr[slot];}

int nvm_config_write(int slot, const uint32_t *words, int n){
	/* The sector erase stalls the whole CPU for up to ~0.5 s */
	uint32_t base = sector_addr[slot];
	FLASH_Unlock();
	FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_WRPERR | FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
	if(FLASH_EraseSector(sector_id[slot], VoltageRange_3) != FLASH_COMPLETE2){
		FLASH_Lock();
		return 0;
	}
	for(int i = 0; i < n; i++){FLASH_ProgramWord(base + 4*i, words[i]);}
	FLASH_Lock();
	return 1;
}

/* ---- System ---- */
void watchdog_kick(void){IWDG->KR = 0xAAAA;}

int system_reset_was_watchdog(void){
	int watchdog = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0;
	__HAL_RCC_CLEAR_RESET_FLAGS();
	return watchdog;
}

void delay_ms(uint32_t ms){HAL_Delay(ms);}

void system_start(void){
	/* Set Interrupt Priorities */
	HAL_NVIC_SetPriority(PWM_ISR, 0x0,0x0); // commutation > communication

	/* Turn on interrupts */
	HAL_UART_Receive_IT(&huart2, (uint8_t *)Serial2RxBuffer, 1);
	HAL_TIM_Base_Start_IT(&TIM_PWM);
}

void system_enter_bootloader(void){
	__disable_irq();
	fault_shutdown();
	volatile uint32_t *request = (volatile uint32_t *)BOOT_REQ_ADDR;
	request[0] = BOOT_REQ_STAY;		// RAM survives the reset; the bootloader reads this
	request[1] = ~BOOT_REQ_STAY;
	NVIC_SystemReset();
}

uint32_t system_uid(int word){return ((const uint32_t *)UID_BASE)[word];}

uint32_t system_bootloader_version(void){
	const boot_image_header_t *bl = (const boot_image_header_t *)(BOOT_BL_BASE + BOOT_HDR_OFFSET);
	return (bl->magic == BOOT_HDR_MAGIC) ? bl->version.u : 0;
}

void led_set(int on){HAL_GPIO_WritePin(LED, on ? GPIO_PIN_SET : GPIO_PIN_RESET);}
