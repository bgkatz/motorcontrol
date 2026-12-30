/*
 * control_sim.c
 *
 * Runs the control firmware on a PC: the real control interrupt, state
 * machine, FOC, encoder math, calibration and CAN protocol sources, compiled
 * unmodified against fake peripherals (sim/stubs) and a simple motor model.
 *
 * The program runs a fixed list of scenarios and prints what the firmware
 * did, one record per line, floats as their float32 bit patterns.  That
 * output is compared against sim/control_reference.txt by
 * tools/test_control.py (`make test`).  The reference was recorded from the
 * firmware as it was before the hardware/control split, so a refactor that
 * is meant to change no behaviour must reproduce it bit for bit.
 *
 * What this does NOT cover: anything in the ST HAL or the register-level
 * setup (clocks, ADC triggering, timer configuration, flash), and timing.
 * The motor model only has to be self-consistent - it is here to exercise the
 * code with realistic signals, not to predict the bench.
 *
 * Everything outside the firmware is computed with + - * / and floor only
 * (no libm sin/cos), and the build disables floating-point contraction, so
 * the output is the same on every IEEE-754 host.
 */
#include <stdarg.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "main.h"
#include "structs.h"
#include "stm32f4xx_it.h"
#include "usart.h"
#include "math_ops.h"
#include "hw_config.h"
#include "user_config.h"

/* ------------------------------------------------------------------------
 * The globals main.c defines on the target
 * ---------------------------------------------------------------------- */
float __float_reg[64];
int __int_reg[256];
PreferenceWriter prefs;
ControllerStruct controller;
ObserverStruct observer;
FSMStruct state;
EncoderStruct comm_encoder;
DRVStruct drv;
CalStruct comm_encoder_cal;
CANTxMessage can_tx;
CANRxMessage can_rx;
const boot_image_header_t image_header = {
	.magic = BOOT_HDR_MAGIC,
	.size = 0x00012340u,
	.crc = 0xC0FFEE11u,
	.board_id = BOOT_BOARD_ID,
	.version = {.f = VERSION_NUM},
	.reserved = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu},
};

/* ------------------------------------------------------------------------
 * Fake peripherals
 * ---------------------------------------------------------------------- */
TIM_TypeDef sim_tim1;
GPIO_TypeDef sim_gpioa, sim_gpiob, sim_gpioc;
CAN_TypeDef sim_can1;
IWDG_TypeDef sim_iwdg;
uint32_t sim_uid[3] = {0x11112222u, 0x33334444u, 0x55556666u};
static ADC_TypeDef sim_adc1, sim_adc2, sim_adc3;

TIM_HandleTypeDef htim1 = {&sim_tim1};
ADC_HandleTypeDef hadc1 = {&sim_adc1}, hadc2 = {&sim_adc2}, hadc3 = {&sim_adc3};
SPI_HandleTypeDef hspi1 = {0, HAL_SPI_STATE_READY}, hspi3 = {0, HAL_SPI_STATE_READY};
UART_HandleTypeDef huart2;
extern CAN_HandleTypeDef hcan1;		// can.c

#define PWM_ARR		2249u			// 180 MHz / (2 * 2250) = 40 kHz, centre-aligned
#define ISR_PER_MS	40

static struct{
	/* motor model */
	double th_m, w_m, i_d, i_q;		// rotor angle (rad), speed (rad/s), currents in the rotor frame (A)
	double v_bus;					// bus voltage (V)
	double load;					// external torque on the rotor (N-m)
	int enc_dir;					// +1: encoder counts up with positive phase sequence.  -1: reversed
	int gate;						// gate drive enabled (set by the DRV8323 stand-ins)
	int adc_override;				// >0: phase A reads this raw value, to provoke an overcurrent fault
	uint32_t noise;					// LCG state for one count of ADC dither
	/* bookkeeping */
	long cycle;						// control interrupts since the program started
	uint32_t hash;					// running hash of what the firmware computed every cycle
	uint32_t console_hash;			// running hash of the firmware's console output
	long console_chars;
	int saves;						// preference_writer_save calls
	int resets;						// NVIC_SystemReset calls
	int in_delay;
	/* CAN */
	int rx_pending;
	uint32_t rx_id, rx_dlc;
	uint8_t rx_data[8];
	uint32_t filter_id, filter_mask;
	int tx_quiet;					// don't print transmitted frames (still hashed)
} sim;

/* Motor: 7 pole pairs, surface PM */
#define M_PP		7.0
#define M_R			0.10			// phase resistance, ohm
#define M_L			60e-6			// phase inductance, H
#define M_FLUX		0.004			// flux linkage, Wb (peak, per phase)
#define M_J			2e-5			// rotor inertia, kg m^2
#define M_B			1e-3			// viscous drag, N-m s/rad
#define M_TH_E0		1.0				// electrical angle at rotor angle zero (rad)
#define TWO_PI		6.283185307179586

static uint32_t fnv(uint32_t h, const void *p, size_t n){
	const uint8_t *b = p;
	for(size_t i = 0; i < n; i++){h = (h ^ b[i])*16777619u;}
	return h;
}

static uint32_t fbits(float f){uint32_t u; memcpy(&u, &f, 4); return u;}

/* Deterministic sine and cosine for the motor model (Taylor series on
 * [-pi/4, pi/4] after quadrant reduction; error ~1e-13) */
static void det_sincos(double x, double *s, double *c){
	double r = x*(1.0/TWO_PI);
	r -= floor(r);								// [0, 1) revolutions
	int q = (int)floor(r*4.0 + 0.5);			// nearest quarter turn, 0..4
	double y = (r - 0.25*q)*TWO_PI;				// [-pi/4, pi/4]
	double y2 = y*y;
	double sy = y*(1.0 - y2/6.0*(1.0 - y2/20.0*(1.0 - y2/42.0*(1.0 - y2/72.0*(1.0 - y2/110.0*(1.0 - y2/156.0))))));
	double cy = 1.0 - y2/2.0*(1.0 - y2/12.0*(1.0 - y2/30.0*(1.0 - y2/56.0*(1.0 - y2/90.0*(1.0 - y2/132.0)))));
	switch(q & 3){
		case 0: *s = sy;  *c = cy;  break;
		case 1: *s = cy;  *c = -sy; break;
		case 2: *s = -sy; *c = -cy; break;
		default:*s = -cy; *c = sy;  break;
	}
}

/* ---- output ---- */
static void put(const char *fmt, ...){		// the real printf; "printf" is redirected to sim_printf
	va_list ap;
	va_start(ap, fmt);
	vfprintf(stdout, fmt, ap);
	va_end(ap);
}
static void pf(float f){put(" %08x", (unsigned)fbits(f));}
static void pfn(const float *f, int n){for(int i = 0; i < n; i++){pf(f[i]);}}

int sim_printf(const char *fmt, ...){
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	int n = vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if(n > (int)sizeof(buf) - 1){n = sizeof(buf) - 1;}
	if(n > 0){
		sim.console_hash = fnv(sim.console_hash, buf, (size_t)n);
		sim.console_chars += n;
	}
	return n;
}

/* ---- HAL stand-ins ---- */
int sim_adc_conversion_done(ADC_HandleTypeDef *hadc){(void)hadc; return 1;}
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim){(void)htim;}
void HAL_UART_IRQHandler(UART_HandleTypeDef *huart){(void)huart;}
void HAL_IncTick(void){}
void HAL_NVIC_DisableIRQ(int irq){(void)irq;}
void HAL_NVIC_EnableIRQ(int irq){(void)irq;}
void __disable_irq(void){}
void NVIC_SystemReset(void){sim.resets++;}
void Error_Handler(void){put("ERROR_HANDLER\n");}
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init){(void)port; (void)init;}
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pin){(void)port; (void)pin;}
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan){(void)hcan; return HAL_OK;}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value){
	if(value == GPIO_PIN_SET){port->ODR |= pin;}
	else{port->ODR &= ~(uint32_t)pin;}
}

static uint16_t encoder_raw(void);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout){
	(void)tx; (void)size; (void)timeout;
	if(hspi == &hspi3){				// encoder: one 16-bit frame
		uint16_t raw = encoder_raw();
		memcpy(rx, &raw, 2);
	}
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *f){
	(void)hcan;
	sim.filter_id = f->FilterIdHigh >> 5;
	sim.filter_mask = f->FilterMaskIdHigh >> 5;
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *header, uint8_t *data){
	(void)hcan; (void)fifo;
	if(!sim.rx_pending){return HAL_ERROR;}
	sim.rx_pending = 0;
	memset(header, 0, sizeof(*header));
	header->StdId = sim.rx_id;
	header->DLC = sim.rx_dlc;
	memcpy(data, sim.rx_data, 8);
	return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t *data, uint32_t *mailbox){
	(void)hcan; (void)mailbox;
	sim.hash = fnv(sim.hash, &header->StdId, 4);
	sim.hash = fnv(sim.hash, &header->DLC, 4);
	sim.hash = fnv(sim.hash, data, header->DLC);
	if(!sim.tx_quiet){
		put("tx %03x %u", (unsigned)header->StdId, (unsigned)header->DLC);
		for(uint32_t i = 0; i < header->DLC; i++){put(" %02x", data[i]);}
		put("\n");
	}
	return HAL_OK;
}

/* ---- parts of the firmware that are not built here ---- */
void drv_enable_gd(DRVStruct d){(void)d; sim.gate = 1;}
void drv_disable_gd(DRVStruct d){(void)d; sim.gate = 0;}
int preference_writer_save(PreferenceWriter *pr){(void)pr; sim.saves++; return 1;}

/* ------------------------------------------------------------------------
 * Motor and sensors
 * ---------------------------------------------------------------------- */
static uint16_t encoder_raw(void){
	double th = sim.enc_dir*sim.th_m;
	double s1, c1, s2, c2;
	det_sincos(th + 0.7, &s1, &c1);
	det_sincos(2.0*th + 0.3, &s2, &c2);
	double r = th*(1.0/TWO_PI);
	r -= floor(r);
	double counts = r*65536.0 + 120.0*s1 + 40.0*s2;		// the sensor's own nonlinearity, in counts
	return (uint16_t)((long)floor(counts + 0.5) & 0xFFFF);
}

static uint32_t adc_counts(double x){
	sim.noise = sim.noise*1664525u + 1013904223u;
	double v = floor(x + 0.5) + (double)((int)((sim.noise >> 16)%3u) - 1);	// one count of dither
	if(v < 0.0){v = 0.0;}
	if(v > 4095.0){v = 4095.0;}
	return (uint32_t)v;
}

static void sensors_update(void){
	/* What the injected conversions triggered by this PWM period read */
	double s, c, sb, cb;
	double th_e = M_PP*sim.th_m + M_TH_E0;
	det_sincos(th_e, &s, &c);
	det_sincos(th_e - TWO_PI/3.0, &sb, &cb);
	double i_a = sim.i_d*c - sim.i_q*s;
	double i_b = sim.i_d*cb - sim.i_q*sb;
	sim_adc1.JDR1 = adc_counts(2048.0 + i_a/(double)I_SCALE);
	sim_adc2.JDR1 = adc_counts(2040.0 + i_b/(double)I_SCALE);
	sim_adc3.JDR1 = adc_counts(sim.v_bus/(double)V_SCALE);
	if(sim.adc_override > 0){sim_adc1.JDR1 = (uint32_t)sim.adc_override;}
}

static void motor_step(void){
	/* One control period of the motor, with the duty cycles the firmware just wrote */
	double v_d = 0.0, v_q = 0.0;
	double w_e = M_PP*sim.w_m;
	if(sim.gate && (sim_tim1.BDTR & TIM_BDTR_MOE)){
		double arr = (double)sim_tim1.ARR;
		double d_u = 1.0 - (double)sim_tim1.CCR1/arr;		// INVERT_DTC: the compare value is the low time
		double d_v = 1.0 - (double)sim_tim1.CCR2/arr;
		double d_w = 1.0 - (double)sim_tim1.CCR3/arr;
		double v_n = (d_u + d_v + d_w)/3.0;
		double v_a = (d_u - v_n)*sim.v_bus, v_b = (d_v - v_n)*sim.v_bus, v_c = (d_w - v_n)*sim.v_bus;
		double s, c, sb, cb, sc, cc;
		double th_e = M_PP*sim.th_m + M_TH_E0;
		det_sincos(th_e, &s, &c);
		det_sincos(th_e - TWO_PI/3.0, &sb, &cb);
		det_sincos(th_e + TWO_PI/3.0, &sc, &cc);
		v_d = (2.0/3.0)*(v_a*c + v_b*cb + v_c*cc);
		v_q = -(2.0/3.0)*(v_a*s + v_b*sb + v_c*sc);
		double di_d = (v_d - M_R*sim.i_d + w_e*M_L*sim.i_q)/M_L;
		double di_q = (v_q - M_R*sim.i_q - w_e*M_L*sim.i_d - w_e*M_FLUX)/M_L;
		sim.i_d += di_d*(double)DT;
		sim.i_q += di_q*(double)DT;
	}
	else{
		sim.i_d *= 0.5;				// gates off: the current dies away through the body diodes
		sim.i_q *= 0.5;
	}
	double torque = 1.5*M_PP*M_FLUX*sim.i_q;
	sim.w_m += (torque - M_B*sim.w_m + sim.load)/M_J*(double)DT;
	sim.th_m += sim.w_m*(double)DT;
}

/* ------------------------------------------------------------------------
 * Running the firmware
 * ---------------------------------------------------------------------- */
static void isr_cycle(void){
	sensors_update();
	TIM1_UP_TIM10_IRQHandler();
	motor_step();
	sim.cycle++;

	/* Everything the control loop computed goes into the running hash, so a
	 * difference in any cycle shows up in the next record that is printed */
	uint32_t h = sim.hash;
	h = fnv(h, &controller.i_a, 3*sizeof(float));
	h = fnv(h, &controller.v_bus, 2*sizeof(float));
	h = fnv(h, &controller.theta_mech, 4*sizeof(float));
	h = fnv(h, &controller.i_d, 4*sizeof(float));
	h = fnv(h, &controller.v_d, 2*sizeof(float));
	h = fnv(h, &controller.dtc_u, 6*sizeof(float));
	h = fnv(h, &controller.d_int, 2*sizeof(float));
	h = fnv(h, &controller.i_d_des, 3*sizeof(float));
	h = fnv(h, controller.commands, 5*sizeof(float));
	h = fnv(h, &controller.v_max, 3*sizeof(float));
	h = fnv(h, &controller.fault, sizeof(controller.fault));
	h = fnv(h, &controller.timeout, sizeof(controller.timeout));
	h = fnv(h, &comm_encoder.angle_singleturn, 6*sizeof(float));
	h = fnv(h, &comm_encoder.raw, 3*sizeof(int));
	h = fnv(h, &sim_tim1.CCR1, 3*sizeof(uint32_t));
	h = fnv(h, &state.state, 3);
	uint8_t pins[3] = {(uint8_t)sim.gate, (uint8_t)((sim_gpioc.ODR >> 5) & 1), (uint8_t)((sim_gpioa.ODR >> 11) & 1)};
	h = fnv(h, pins, 3);
	sim.hash = h;
}

void HAL_Delay(uint32_t ms){
	/* On the target the control interrupt keeps running during a delay */
	sim.in_delay++;
	for(uint32_t i = 0; i < ms*ISR_PER_MS; i++){isr_cycle();}
	sim.in_delay--;
}

static void run(long cycles){
	/* Control interrupt every cycle, main loop work every millisecond */
	for(long i = 0; i < cycles; i++){
		isr_cycle();
		if((sim.cycle % ISR_PER_MS) == 0){run_fsm_slow(&state);}
	}
}

static void record(const char *tag){
	/* One line of firmware and motor state */
	put("%s %ld %d %d %d", tag, sim.cycle, state.state, sim.gate, (int)controller.fault);
	float motor[4] = {(float)sim.th_m, (float)sim.w_m, (float)sim.i_d, (float)sim.i_q};
	pfn(motor, 4);
	pf(controller.theta_mech); pf(controller.dtheta_mech); pf(controller.theta_elec);
	pf(controller.i_d); pf(controller.i_q); pf(controller.i_d_des); pf(controller.i_q_des);
	pf(controller.v_d); pf(controller.v_q);
	pf(controller.dtc_u); pf(controller.dtc_v); pf(controller.dtc_w);
	pf(controller.v_bus_filt); pf(controller.fw_int);
	pf(comm_encoder.angle_multiturn); pf(comm_encoder.velocity); pf(comm_encoder.elec_angle);
	put(" %08x\n", (unsigned)sim.hash);
}

static void run_recorded(const char *tag, long cycles, long every){
	for(long done = 0; done < cycles; done += every){
		run((cycles - done) < every ? (cycles - done) : every);
		record(tag);
	}
}

static void console_record(void){
	put("console %ld %08x saves %d\n", sim.console_chars, (unsigned)sim.console_hash, sim.saves);
}

/* ---- CAN from the host side ---- */
static void can_send(uint32_t id, const uint8_t *data, uint32_t dlc){
	/* The hardware filter only passes this node's frames */
	if((id & sim.filter_mask) != (sim.filter_id & sim.filter_mask)){return;}
	sim.rx_id = id;
	sim.rx_dlc = dlc;
	memset(sim.rx_data, 0, 8);
	memcpy(sim.rx_data, data, dlc);
	sim.rx_pending = 1;
	run(1);							// the control interrupt polls the receive FIFO
}
static void can_op(uint32_t opcode, const uint8_t *data, uint32_t dlc){can_send((opcode << 7) | (uint32_t)CAN_ID, data, dlc);}
static void can_two_floats(uint32_t opcode, float a, float b){
	uint8_t d[8];
	memcpy(&d[0], &a, 4);
	memcpy(&d[4], &b, 4);
	can_op(opcode, d, 8);
}
static void can_float(uint32_t opcode, float a){
	uint8_t d[4];
	memcpy(d, &a, 4);
	can_op(opcode, d, 4);
}
static void can_byte(uint32_t opcode, uint8_t b){can_op(opcode, &b, 1);}
static void can_legacy(float p, float v, float kp, float kd, float t){
	/* The packed 8-byte command, built the way a legacy master builds it */
	int p_int = float_to_uint(p, P_MIN, P_MAX, 16);
	int v_int = float_to_uint(v, V_MIN, V_MAX, 12);
	int kp_int = float_to_uint(kp, KP_MIN, KP_MAX, 12);
	int kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12);
	int t_int = float_to_uint(t, -I_MAX*KT*GR, I_MAX*KT*GR, 12);
	uint8_t d[8] = {p_int >> 8, p_int & 0xFF, v_int >> 4, ((v_int & 0xF) << 4) | (kp_int >> 8), kp_int & 0xFF,
			kd_int >> 4, ((kd_int & 0xF) << 4) | (t_int >> 8), t_int & 0xFF};
	can_send((uint32_t)CAN_ID, d, 8);
}
static void can_legacy_special(uint8_t code){
	uint8_t d[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, code};
	can_send((uint32_t)CAN_ID, d, 8);
}
static void commands_record(const char *tag){
	put("%s", tag);
	pfn(controller.commands, 5);
	put(" %d\n", controller.timeout);
}

/* ---- start-up ---- */
static void config_defaults(void){
	/* The values main() gives an erased chip */
	memset(__float_reg, 0, sizeof(__float_reg));
	memset(__int_reg, 0, sizeof(__int_reg));
	I_BW = 1000.0f; I_MAX = 40.0f; I_FW_MAX = 0.0f;
	CAN_ID = 1; CAN_MASTER = 0; CAN_TIMEOUT = 1000;
	TEMP_MAX = 125.0f; I_MAX_CONT = 14.0f; I_CAL = 5.0f;
	PPAIRS = 21.0f; GR = 1.0f; KT = 1.0f;
	KP_MAX = 500.0f; KD_MAX = 5.0f;
	P_MAX = 12.5f; P_MIN = -12.5f; V_MAX = 65.0f; V_MIN = -65.0f;
}

static void boot(void){
	/* What main() does between loading the config and starting the main
	 * loop, minus the peripheral and DRV8323 setup.  The motor keeps its
	 * state: this is a reset of the controller, not of the world */
	memset(&controller, 0, sizeof(controller));
	memset(&comm_encoder, 0, sizeof(comm_encoder));
	memset(&comm_encoder_cal, 0, sizeof(comm_encoder_cal));
	memset(&state, 0, sizeof(state));
	memset(&can_tx, 0, sizeof(can_tx));
	memset(&can_rx, 0, sizeof(can_rx));
	hcan1.Instance = CAN1;
	sim_tim1.ARR = PWM_ARR;
	sim_tim1.BDTR = TIM_BDTR_MOE;
	sim.gate = 0;
	sim.rx_pending = 0;
	sim.adc_override = 0;
	sim.i_d = 0.0;
	sim.i_q = 0.0;

	init_controller_params(&controller);
	memset(&comm_encoder_cal.cal_position, 0, sizeof(EncoderStruct));
	comm_encoder.m_zero = M_ZERO;
	comm_encoder.e_zero = E_ZERO;
	comm_encoder.ppairs = PPAIRS;
	if(EN_ENC_LINEARIZATION){memcpy(&comm_encoder.offset_lut, &ENCODER_LUT, sizeof(comm_encoder.offset_lut));}
	else{memset(&comm_encoder.offset_lut, 0, sizeof(comm_encoder.offset_lut));}
	ps_warmup(&comm_encoder, 100);

	controller.dtc_u = 0.0f;
	controller.dtc_v = 0.0f;
	controller.dtc_w = 0.0f;
	set_dtc(&controller);
	HAL_GPIO_WritePin(ENABLE_PIN, GPIO_PIN_SET);
	sensors_update();
	zero_current(&controller);
	drv_disable_gd(drv);
	controller.gate_drive_enabled = 0;

	can_rx_init(&can_rx);
	can_tx_init(&can_tx);
	state.state = MENU_MODE;
	state.next_state = MENU_MODE;
	state.ready = 1;
	state.print_pending = 1;

	put("boot %d %d %u %u %u", controller.adc_a_offset, controller.adc_b_offset,
			(unsigned)sim_tim1.CCR1, (unsigned)sim_tim1.CCR2, (unsigned)sim_tim1.CCR3);
	pf(controller.i_scale); pf(controller.k_d); pf(controller.ki_d); pf(controller.ki_fw);
	pf(controller.flux_linkage); pf(controller.i_oc_limit);
	put("\n");
}

static void world_reset(int enc_dir){
	sim.th_m = 0.3;
	sim.w_m = 0.0;
	sim.i_d = 0.0;
	sim.i_q = 0.0;
	sim.v_bus = 24.0;
	sim.load = 0.0;
	sim.enc_dir = enc_dir;
	sim.noise = 12345u;
}

/* ------------------------------------------------------------------------
 * Scenarios
 * ---------------------------------------------------------------------- */
static uint32_t rng_state;
static float rnd(float lo, float hi){		// uniform, deterministic
	rng_state = rng_state*1664525u + 1013904223u;
	return lo + (hi - lo)*((float)(rng_state >> 8)*(1.0f/16777216.0f));
}

static void scenario_math(void){
	put("# math: sincos_lut, dq0, abc, svm, limit_norm, packing\n");
	static const float edge[] = {0.0f, -0.0f, 1e-8f, -1e-8f, PI_OVER_2_F, PI_F, TWO_PI_F, -TWO_PI_F, 6.2831850f, -6.2831850f,
			0.012271846f, 3.1293209f, 100.0f, -100.0f, 2000.0f, -2000.0f};
	for(unsigned i = 0; i < sizeof(edge)/sizeof(edge[0]); i++){
		float s, c;
		sincos_lut(edge[i], &s, &c);
		put("sincos"); pf(edge[i]); pf(s); pf(c); put("\n");
	}
	rng_state = 1;
	for(int i = 0; i < 400; i++){
		float th = rnd(-20.0f, 20.0f), s, c;
		sincos_lut(th, &s, &c);
		put("sincos"); pf(th); pf(s); pf(c); pf(sin_lut(th)); pf(cos_lut(th)); put("\n");
	}
	for(int i = 0; i < 200; i++){
		float th = rnd(-7.0f, 7.0f), d = rnd(-50.0f, 50.0f), q = rnd(-50.0f, 50.0f), a, b, c, d2, q2;
		abc(th, d, q, &a, &b, &c);
		dq0(th, a, b, c, &d2, &q2);
		put("park"); pf(th); pf(d); pf(q); pf(a); pf(b); pf(c); pf(d2); pf(q2); put("\n");
	}
	for(int i = 0; i < 200; i++){
		float v_max = (i % 20 == 0) ? 0.0f : ((i % 20 == 1) ? -1.0f : rnd(1.0f, 30.0f));
		float lim = (i % 3 == 0) ? 40.0f : 12.0f;		// some inside the linear range, some saturating
		float u = rnd(-lim, lim), v = rnd(-lim, lim), w = rnd(-lim, lim), du, dv, dw;
		svm(v_max, u, v, w, &du, &dv, &dw);
		put("svm"); pf(v_max); pf(u); pf(v); pf(w); pf(du); pf(dv); pf(dw); put("\n");
	}
	for(int i = 0; i < 100; i++){
		float x = rnd(-60.0f, 60.0f), y = rnd(-60.0f, 60.0f), lim = rnd(0.0f, 50.0f), x0 = x, y0 = y, z = x;
		limit_norm(&x, &y, lim);
		limit(&z, -lim, 0.5f*lim);
		put("limit"); pf(x0); pf(y0); pf(lim); pf(x); pf(y); pf(z);
		pf(fast_fmaxf(x0, y0)); pf(fast_fminf(x0, y0)); pf(fmaxf3(x0, y0, lim)); pf(fminf3(x0, y0, lim)); put("\n");
	}
	for(int i = 0; i < 100; i++){
		float lo = rnd(-100.0f, 0.0f), hi = rnd(1.0f, 100.0f), x = rnd(lo, hi);
		int bits = (i & 1) ? 12 : 16;
		int u = float_to_uint(x, lo, hi, bits);
		put("pack %d %d", bits, u); pf(x); pf(lo); pf(hi); pf(uint_to_float(u, lo, hi, bits)); put("\n");
	}
}

static void encoder_record(const char *tag){
	put("%s %d %d %d", tag, comm_encoder.raw, comm_encoder.count, comm_encoder.turns);
	pf(comm_encoder.angle_singleturn); pf(comm_encoder.angle_multiturn); pf(comm_encoder.elec_angle);
	pf(comm_encoder.velocity); pf(comm_encoder.elec_velocity);
	put(" %d\n", comm_encoder.count_buff[N_POS_SAMPLES-1]);
}

static void scenario_encoder(void){
	put("# encoder: ps_sample with zero offsets, a linearization table, wraps in both directions\n");
	config_defaults();
	world_reset(1);
	M_ZERO = 1234;
	E_ZERO = 777;
	PPAIRS = 7.0f;
	for(int i = 0; i < N_LUT; i++){(&ENCODER_LUT)[i] = (i*37) % 211 - 105;}
	static const double start[] = {0.3, 3.0, 5.5, -0.2};
	for(int k = 0; k < 4; k++){
		/* the first sample decides the starting turn count */
		sim.th_m = start[k];
		boot();
		ps_sample(&comm_encoder, DT);
		encoder_record("enc_first");
	}
	/* forward through several turns, then back through zero into negative turns */
	sim.th_m = 0.3;
	boot();
	for(int i = 0; i < 3000; i++){
		double w = (i < 1000) ? 900.0 : -1400.0;
		sim.th_m += w*(double)DT;
		ps_sample(&comm_encoder, DT);
		if((i % 25) == 0){encoder_record("enc");}
	}
	/* a long way from zero: velocity resolution must not depend on position */
	comm_encoder.turns = 20000;
	for(int i = 0; i < 60; i++){
		sim.th_m += 3.0*(double)DT;
		ps_sample(&comm_encoder, DT);
		if((i % 10) == 9){encoder_record("enc_far");}
	}
}

static void lut_record(void){
	put("cal %d %d %d %d", PHASE_ORDER, (int)PPAIRS, E_ZERO, comm_encoder_cal.ezero);
	pf(PPAIRS);
	put(" %08x\n", (unsigned)fnv(2166136261u, &ENCODER_LUT, N_LUT*sizeof(int)));
	for(int i = 0; i < N_LUT; i += 16){
		put("lut %d", i);
		for(int j = 0; j < 16; j++){put(" %d", (&ENCODER_LUT)[i + j]);}
		put("\n");
	}
}

static void calibrate(void){
	/* 'c' on the serial console, then wait for the firmware to finish and save */
	update_fsm(&state, CAL_CMD);
	run(2);
	record("cal_start");
	long limit = 40L*40000L;
	while((state.state != MENU_MODE) && (limit > 0)){
		run(20000);
		limit -= 20000;
		record("cal_run");
	}
	run(ISR_PER_MS);
	lut_record();
	console_record();
}

static void angle_check(const char *tag){
	/* How well the firmware's electrical angle agrees with the motor's, over
	 * a revolution with the gate drive off: with the linearization table
	 * calibration produced, and with the table zeroed for comparison */
	int saved[N_LUT];
	memcpy(saved, comm_encoder.offset_lut, sizeof(saved));
	put("%s", tag);
	for(int pass = 0; pass < 2; pass++){
		if(pass){memset(comm_encoder.offset_lut, 0, sizeof(comm_encoder.offset_lut));}
		double worst = 0.0;
		for(int i = 0; i < 4000; i++){
			sim.th_m += (pass ? -1.0 : 1.0)*TWO_PI/4000.0;		// there and back
			run(1);
			double err = ((double)comm_encoder.elec_angle - (M_PP*sim.th_m + M_TH_E0))*(1.0/TWO_PI);
			err -= floor(err + 0.5);
			if(err < 0.0){err = -err;}
			if(err > worst){worst = err;}
		}
		pf((float)(worst*TWO_PI));
	}
	put("\n");
	memcpy(comm_encoder.offset_lut, saved, sizeof(saved));
}

static void scenario_motor(int enc_dir){
	put("# calibration and motor mode, encoder direction %d\n", enc_dir);
	config_defaults();
	world_reset(enc_dir);
	boot();
	run(400);
	record("menu");
	calibrate();

	/* power cycle, with the torque constant set up as the setup menu would */
	KT = (float)(1.5*M_PP*M_FLUX);
	boot();
	run(400);
	if(enc_dir > 0){angle_check("elec_angle_error");}

	/* enter motor mode over CAN and hold a position */
	sim.tx_quiet = 1;
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
	run(4);
	record("motor_enter");
	float p0 = comm_encoder.angle_multiturn;
	can_two_floats(CAN_OP_SET_GAINS, 2.0f, 0.02f);
	can_two_floats(CAN_OP_SET_PV, p0 + 1.0f, 0.0f);
	for(int i = 0; i < 40; i++){		// a master re-sends its command; 0.5 s here
		can_two_floats(CAN_OP_SET_PV, p0 + 1.0f, 0.0f);
		run_recorded("pos", 499, 499);
	}
	put("pos_error"); pf(comm_encoder.angle_multiturn - (p0 + 1.0f)); put("\n");

	/* a load on the shaft */
	sim.load = -0.2;
	for(int i = 0; i < 20; i++){
		can_two_floats(CAN_OP_SET_PV, p0 + 1.0f, 0.0f);
		run_recorded("load", 499, 499);
	}
	sim.load = 0.0;

	/* velocity control: damping gain only */
	can_two_floats(CAN_OP_SET_GAINS, 0.0f, 0.01f);
	for(int i = 0; i < 40; i++){
		can_two_floats(CAN_OP_SET_PV, 0.0f, (i < 20) ? 40.0f : -25.0f);
		run_recorded("vel", 499, 499);
	}

	/* feed-forward torque only */
	can_two_floats(CAN_OP_SET_GAINS, 0.0f, 0.0f);
	for(int i = 0; i < 20; i++){
		can_float(CAN_OP_SET_TFF, (i < 10) ? 0.3f : -0.15f);
		run_recorded("tff", 499, 499);
	}

	/* stop sending: the command timeout zeroes the commands */
	commands_record("before_timeout");
	run_recorded("timeout", 1600, 200);
	commands_record("after_timeout");

	/* back to the menu: gate drive off, commands cleared */
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MENU_MODE);
	run(4);
	record("menu_exit");
	commands_record("after_exit");
	sim.tx_quiet = 0;
	console_record();
}

static void scenario_field_weakening(void){
	put("# field weakening: torque command into the voltage limit, with and without I_FW_MAX\n");
	config_defaults();
	world_reset(1);
	boot();
	run(400);
	calibrate();
	KT = (float)(1.5*M_PP*M_FLUX);
	sim.tx_quiet = 1;
	for(int pass = 0; pass < 2; pass++){
		I_FW_MAX = pass ? 15.0f : 0.0f;
		sim.w_m = 0.0;
		boot();
		run(400);
		can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
		run(4);
		for(int i = 0; i < 60; i++){
			can_float(CAN_OP_SET_TFF, (i < 45) ? 0.8f : -0.8f);
			run_recorded(pass ? "fw" : "nofw", 999, 999);
		}
		put("fw_speed %d", pass); pf((float)sim.w_m); pf(controller.fw_int); put("\n");
		can_byte(CAN_OP_CONTROL, CAN_CTRL_MENU_MODE);
		run(4);
	}
	/* a sagging bus mid-run */
	boot();
	run(400);
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
	run(4);
	for(int i = 0; i < 30; i++){
		sim.v_bus = (i < 10) ? 24.0 : ((i < 20) ? 14.0 : 30.0);
		can_float(CAN_OP_SET_TFF, 0.5f);
		run_recorded("sag", 999, 999);
	}
	sim.v_bus = 24.0;
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MENU_MODE);
	run(4);
	sim.tx_quiet = 0;
	console_record();
}

static void scenario_can(void){
	put("# CAN protocol: clamping, rejection, replies, reads, legacy frames, gear ratio\n");
	config_defaults();
	world_reset(1);
	PPAIRS = 7.0f;
	GR = 6.0f;
	KT = 0.042f;
	CAN_ID = 5;
	CAN_MASTER = 3;
	sim.th_m = 2.0;
	boot();
	run(400);
	record("menu");

	/* float commands: in range, out of range, NaN, wrong length, wrong node */
	can_two_floats(CAN_OP_SET_PV, 1.5f, -3.0f);			commands_record("pv");
	can_two_floats(CAN_OP_SET_PV, 100.0f, -100.0f);		commands_record("pv_clamp");
	can_two_floats(CAN_OP_SET_PV, NAN, 1.0f);			commands_record("pv_nan");
	can_two_floats(CAN_OP_SET_PV, 1.0f, NAN);			commands_record("pv_nan");
	can_two_floats(CAN_OP_SET_PV, INFINITY, -INFINITY);	commands_record("pv_inf");
	can_two_floats(CAN_OP_SET_GAINS, 20.0f, 1.0f);		commands_record("gains");
	can_two_floats(CAN_OP_SET_GAINS, 1e6f, -4.0f);		commands_record("gains_clamp");
	can_two_floats(CAN_OP_SET_GAINS, NAN, NAN);			commands_record("gains_nan");
	can_float(CAN_OP_SET_TFF, 2.0f);					commands_record("tff");
	can_float(CAN_OP_SET_TFF, -1e9f);					commands_record("tff_clamp");
	can_float(CAN_OP_SET_TFF, NAN);						commands_record("tff_nan");
	{
		uint8_t d[8] = {1, 2, 3, 4, 5, 6, 7, 8};
		can_op(CAN_OP_SET_PV, d, 7);					commands_record("pv_short");
		can_op(CAN_OP_SET_TFF, d, 8);					commands_record("tff_long");
		can_op(0x9, d, 8);								commands_record("unknown_op");
		can_send((CAN_OP_SET_PV << 7) | 6u, d, 8);		commands_record("other_node");
	}

	/* reply format and reads.  Reads must not reset the command timeout */
	controller.timeout = 123;
	{
		uint8_t fmt[2] = {CAN_VAR_V_BUS, CAN_VAR_MODE};
		can_op(CAN_OP_SET_REPLY_FORMAT, fmt, 2);
		can_two_floats(CAN_OP_SET_GAINS, 1.0f, 0.1f);
		controller.timeout = 123;
		for(uint8_t id = 0; id < 30; id += 2){
			uint8_t pair[2] = {id, (uint8_t)(id + 1)};
			can_op(CAN_OP_READ_VARS, pair, 2);
		}
		uint8_t one = CAN_VAR_KT;
		can_op(CAN_OP_READ_VARS, &one, 1);
		uint8_t legacy_read[3] = {CAN_LEGACY_READ_VAR, CAN_VAR_GR, CAN_VAR_I_MAX};
		can_send((uint32_t)CAN_ID, legacy_read, 2);
		can_send((uint32_t)CAN_ID, legacy_read, 3);
	}
	commands_record("after_reads");

	/* legacy packed commands */
	can_legacy(3.25f, -10.0f, 100.0f, 2.5f, 1.0f);		commands_record("legacy");
	can_legacy(-12.5f, 65.0f, 0.0f, 5.0f, -10.0f);		commands_record("legacy");
	can_legacy_special(0xFE);							// zero position: saved by the main loop
	run(2*ISR_PER_MS);
	put("zero %d %d\n", M_ZERO, sim.saves);
	can_legacy_special(0xFC);							// motor mode
	run(4);
	record("legacy_motor");
	can_legacy(0.0f, 0.0f, 0.0f, 0.0f, 0.5f);
	run_recorded("legacy_run", 2000, 500);
	can_byte(CAN_OP_CONTROL, CAN_CTRL_ZERO);			// ignored outside the menu
	run(2*ISR_PER_MS);
	put("zero %d %d\n", M_ZERO, sim.saves);
	can_legacy_special(0xFD);							// menu
	run(4);
	record("legacy_menu");

	/* firmware update commands: identify, and enter only from the menu */
	{
		for(uint8_t item = 0; item < 9; item++){
			uint8_t info[2] = {BOOT_CMD_GET_INFO, item};
			can_op(CAN_OP_BOOT_CMD, info, 2);
		}
		uint8_t bad[2] = {BOOT_CMD_GET_INFO, 0x7F};
		can_op(CAN_OP_BOOT_CMD, bad, 2);
		can_op(CAN_OP_BOOT_CMD, bad, 1);
		uint8_t enter[5] = {BOOT_CMD_ENTER};
		uint32_t key = BOOT_KEY;
		can_op(CAN_OP_BOOT_CMD, enter, 5);				// wrong key
		memcpy(&enter[1], &key, 4);
		can_op(CAN_OP_BOOT_CMD, enter, 4);				// wrong length
		can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
		run(4);
		can_op(CAN_OP_BOOT_CMD, enter, 5);				// refused in motor mode
		put("boot_pending %d\n", state.bootloader_pending);
		can_byte(CAN_OP_CONTROL, CAN_CTRL_MENU_MODE);
		run(4);
		can_op(CAN_OP_BOOT_CMD, enter, 5);				// accepted
		put("boot_pending %d\n", state.bootloader_pending);
		state.bootloader_pending = 0;					// the restart itself writes to target RAM: not run here
		uint8_t data_frame[8] = {BOOT_CMD_DATA, 1, 2, 3, 4, 5, 6, 7};
		can_op(CAN_OP_BOOT_CMD, data_frame, 8);			// data frames are never answered
	}
	console_record();
}

static void scenario_faults(void){
	put("# faults: overvoltage in any state, overcurrent only while driving, clearing\n");
	config_defaults();
	world_reset(1);
	PPAIRS = 7.0f;
	KT = 0.042f;
	I_MAX = 20.0f;			// trips at 30 A; the current sense reads to about 41 A
	boot();
	run(400);

	/* overvoltage with the gates off */
	sim.v_bus = 45.0;
	run_recorded("ov", 40, 10);
	sim.v_bus = 24.0;
	run(ISR_PER_MS);
	put("fault_capture %d", (int)controller.fault); pf(controller.fault_vbus); pf(controller.fault_iabs); put("\n");
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);		// refused while faulted
	run(4);
	record("ov_latched");
	update_fsm(&state, MENU_CMD);						// esc clears it
	run(4);
	record("ov_cleared");

	/* soft limit: above V_BUS_MAX the torque command is cut, no fault */
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
	run(4);
	sim.tx_quiet = 1;
	for(int i = 0; i < 12; i++){
		sim.v_bus = (i >= 4 && i < 8) ? 41.5 : 24.0;
		can_float(CAN_OP_SET_TFF, 0.2f);
		run_recorded("soft_ov", 499, 499);
	}
	sim.tx_quiet = 0;

	/* overcurrent while driving */
	sim.adc_override = 4095;
	run_recorded("oc", 8, 2);
	sim.adc_override = 0;
	run(ISR_PER_MS);
	put("fault_capture %d", (int)controller.fault); pf(controller.fault_vbus); pf(controller.fault_iabs); put("\n");
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MENU_MODE);
	run(4);
	record("oc_cleared");

	/* the same reading with the gates off is not a fault */
	sim.adc_override = 4095;
	run_recorded("oc_idle", 8, 4);
	sim.adc_override = 0;

	/* both at once, from motor mode */
	can_byte(CAN_OP_CONTROL, CAN_CTRL_MOTOR_MODE);
	run(4);
	sim.adc_override = 1;
	sim.v_bus = 50.0;
	run_recorded("both", 4, 2);
	sim.adc_override = 0;
	sim.v_bus = 24.0;
	run(ISR_PER_MS);
	put("fault_capture %d", (int)controller.fault); pf(controller.fault_vbus); pf(controller.fault_iabs); put("\n");
	update_fsm(&state, MENU_CMD);
	run(4);
	record("both_cleared");
	console_record();
}

static void type(const char *text){
	for(const char *p = text; *p; p++){
		update_fsm(&state, *p);
		run(2*ISR_PER_MS);
	}
}

static void scenario_console(void){
	put("# serial console: menu, setup commands, encoder display, zero\n");
	config_defaults();
	world_reset(1);
	boot();
	run(2*ISR_PER_MS);
	console_record();
	type("s");
	console_record();
	type("b2500\r");					// clamped to 2000
	type("i200\r");					// clamped to 127
	type("m7\r");
	type("l35.5\r");
	type("f12\r");
	type("t0\r");
	type("h100\r");
	type("c10\r");
	type("a4\r");
	type("g6\r");
	type("k0.05\r");
	type("x300\r");
	type("d3\r");
	type("p9\r");
	type("v30\r");
	type("q1\r");						// not a command
	type("b99999999999\r");			// more characters than the buffer holds
	type("g0\r");						// zero gear ratio is refused
	console_record();
	put("setup"); pfn(__float_reg, 26); put("\n");
	put("setup_int %d %d %d %d %d %d\n", PHASE_ORDER, CAN_ID, CAN_MASTER, CAN_TIMEOUT, M_ZERO, E_ZERO);
	type("\x1b");
	type("e");
	sim.w_m = 5.0;
	run(1000*ISR_PER_MS);
	sim.w_m = 0.0;
	console_record();
	type("\x1b");
	type("z");
	put("zero %d %d\n", M_ZERO, sim.saves);
	console_record();
}

int main(void){
	sim.hash = 2166136261u;
	sim.console_hash = 2166136261u;
	scenario_math();
	scenario_encoder();
	scenario_motor(1);
	scenario_motor(-1);
	scenario_field_weakening();
	scenario_can();
	scenario_faults();
	scenario_console();
	put("end %ld %08x\n", sim.cycle, (unsigned)sim.hash);
	return 0;
}
