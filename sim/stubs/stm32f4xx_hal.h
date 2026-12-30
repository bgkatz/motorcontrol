/*
 * Stand-in for the ST HAL, for building the control firmware on a PC
 * (sim/control_sim.c, `make test`).  It is found ahead of the real one
 * because sim/stubs comes first on the include path.
 *
 * Only what the control sources actually touch is here: fake register
 * blocks the simulation reads and writes, and the handful of HAL calls
 * and constants those sources use.  The values of the constants are
 * arbitrary unless the simulation interprets them.
 */
#ifndef SIM_STM32F4XX_HAL_H
#define SIM_STM32F4XX_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum {HAL_OK = 0, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT} HAL_StatusTypeDef;
typedef enum {DISABLE = 0, ENABLE = !DISABLE} FunctionalState;

/* ---- Timer ---- */
typedef struct{uint32_t ARR, CCR1, CCR2, CCR3, BDTR;} TIM_TypeDef;
typedef struct{TIM_TypeDef *Instance;} TIM_HandleTypeDef;
extern TIM_TypeDef sim_tim1;
#define TIM1				(&sim_tim1)
#define TIM_BDTR_MOE		(1u<<15)
#define TIM_CHANNEL_1		0x0u
#define TIM_CHANNEL_2		0x4u
#define TIM_CHANNEL_3		0x8u
#define __HAL_TIM_SET_COMPARE(h, ch, v) \
	(((ch) == TIM_CHANNEL_1) ? ((h)->Instance->CCR1 = (v)) : \
	 ((ch) == TIM_CHANNEL_2) ? ((h)->Instance->CCR2 = (v)) : ((h)->Instance->CCR3 = (v)))
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *htim);
#define TIM1_UP_TIM10_IRQn	25

/* ---- ADC ---- */
typedef struct{uint32_t SR, JDR1;} ADC_TypeDef;
typedef struct{ADC_TypeDef *Instance;} ADC_HandleTypeDef;
#define ADC_FLAG_JEOC		0x4u
/* The injected conversion is always complete in the simulation */
#define __HAL_ADC_GET_FLAG(h, f)	(sim_adc_conversion_done(h))
#define __HAL_ADC_CLEAR_FLAG(h, f)	((void)0)
int sim_adc_conversion_done(ADC_HandleTypeDef *hadc);

/* ---- GPIO ---- */
typedef struct{uint32_t ODR;} GPIO_TypeDef;
typedef enum {GPIO_PIN_RESET = 0, GPIO_PIN_SET} GPIO_PinState;
typedef struct{uint32_t Pin, Mode, Pull, Speed, Alternate;} GPIO_InitTypeDef;
extern GPIO_TypeDef sim_gpioa, sim_gpiob, sim_gpioc;
#define GPIOA				(&sim_gpioa)
#define GPIOB				(&sim_gpiob)
#define GPIOC				(&sim_gpioc)
#define GPIO_PIN_2			(1u<<2)
#define GPIO_PIN_3			(1u<<3)
#define GPIO_PIN_4			(1u<<4)
#define GPIO_PIN_5			(1u<<5)
#define GPIO_PIN_8			(1u<<8)
#define GPIO_PIN_9			(1u<<9)
#define GPIO_PIN_11			(1u<<11)
#define GPIO_PIN_13			(1u<<13)
#define GPIO_PIN_14			(1u<<14)
#define GPIO_PIN_15			(1u<<15)
#define GPIO_MODE_AF_PP		2
#define GPIO_NOPULL			0
#define GPIO_SPEED_FREQ_VERY_HIGH	3
#define GPIO_AF9_CAN1		9
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState value);
void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init);
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pin);

/* ---- SPI ---- */
typedef enum {HAL_SPI_STATE_READY = 1, HAL_SPI_STATE_BUSY} HAL_SPI_StateTypeDef;
typedef struct{void *Instance; HAL_SPI_StateTypeDef State;} SPI_HandleTypeDef;
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout);

/* ---- UART ---- */
typedef struct{void *Instance;} UART_HandleTypeDef;
void HAL_UART_IRQHandler(UART_HandleTypeDef *huart);

/* ---- bxCAN ---- */
typedef struct{uint32_t ESR;} CAN_TypeDef;
typedef struct{
	uint32_t Prescaler, Mode, SyncJumpWidth, TimeSeg1, TimeSeg2;
	FunctionalState TimeTriggeredMode, AutoBusOff, AutoWakeUp, AutoRetransmission, ReceiveFifoLocked, TransmitFifoPriority;
} CAN_InitTypeDef;
typedef struct{CAN_TypeDef *Instance; CAN_InitTypeDef Init;} CAN_HandleTypeDef;
typedef struct{uint32_t StdId, ExtId, IDE, RTR, DLC, Timestamp, FilterMatchIndex;} CAN_RxHeaderTypeDef;
typedef struct{uint32_t StdId, ExtId, IDE, RTR, DLC; FunctionalState TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef struct{
	uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow, FilterFIFOAssignment;
	uint32_t FilterBank, FilterMode, FilterScale, FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
extern CAN_TypeDef sim_can1;
#define CAN1				(&sim_can1)
#define CAN_MODE_NORMAL		0
#define CAN_SJW_1TQ			0
#define CAN_BS1_12TQ		0
#define CAN_BS2_2TQ			0
#define CAN_RX_FIFO0		0
#define CAN_FILTER_FIFO0	0
#define CAN_FILTERMODE_IDMASK	0
#define CAN_FILTERSCALE_32BIT	1
#define CAN_ID_STD			0
#define CAN_RTR_DATA		0
#define CAN1_RX0_IRQn		20
HAL_StatusTypeDef HAL_CAN_Init(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *header, uint8_t *data);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *header, uint8_t *data, uint32_t *mailbox);
#define __HAL_RCC_CAN1_CLK_ENABLE()		((void)0)
#define __HAL_RCC_CAN1_CLK_DISABLE()	((void)0)
#define __HAL_RCC_GPIOB_CLK_ENABLE()	((void)0)

/* ---- Core, watchdog, misc ---- */
typedef struct{uint32_t KR, PR, RLR;} IWDG_TypeDef;
extern IWDG_TypeDef sim_iwdg;
#define IWDG				(&sim_iwdg)
extern uint32_t sim_uid[3];
#define UID_BASE			((uintptr_t)sim_uid)
void HAL_IncTick(void);
void HAL_Delay(uint32_t ms);
void HAL_NVIC_DisableIRQ(int irq);
void HAL_NVIC_EnableIRQ(int irq);
void NVIC_SystemReset(void);
void __disable_irq(void);

#endif
