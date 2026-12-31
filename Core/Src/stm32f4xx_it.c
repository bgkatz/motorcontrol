/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2020 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usart.h"
#include "app.h"
#include "platform/gate_driver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
 
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#ifdef ISR_TIMING
/* Bench diagnostic (make EXTRA_DEFS=-DISR_TIMING), read from a debugger:
 * how long the control interrupt takes and how often it starts, in CPU
 * clock cycles (DWT cycle counter).  Write 1 to .reset to start a new
 * min/max window.  .late counts interrupts that started more than 1.5
 * periods after the one before, i.e. a missed cycle.
 * stage_last / stage_max: time from entry to each isr_stamp(n) in control/
 * (0 watchdog, 1 ADC, 2 unused, 3 encoder read, 4 rest of
 * ps_sample, 5 fault check, 6 torque_control, 7 current_reference,
 * 8 commutate, 9 end of run_fsm, 10 CAN); run_* is to the end of the handler.  A stage not passed keeps its old stage_last */
volatile struct {
	uint32_t run_last, run_min, run_max;		// entry to exit, cycles
	uint32_t period_last, period_min, period_max;	// entry to entry, cycles
	uint32_t count, late;
	uint32_t period_nominal;			// cycles per control period, set by the debugger (0 = late not counted)
	uint32_t reset;
	uint32_t t_prev, started;
	uint32_t stage_last[12], stage_max[12];
} isr_timing;

void isr_stamp(int stage)
{
	uint32_t t = DWT->CYCCNT - isr_timing.t_prev;
	isr_timing.stage_last[stage] = t;
	if(t > isr_timing.stage_max[stage]){isr_timing.stage_max[stage] = t;}
}

static inline uint32_t isr_timing_enter(void)
{
	if(!isr_timing.started){
		CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
		DWT->CYCCNT = 0;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
		isr_timing.started = 1;
		isr_timing.reset = 1;
		isr_timing.t_prev = 0;
		return DWT->CYCCNT;
	}
	uint32_t t = DWT->CYCCNT;
	uint32_t period = t - isr_timing.t_prev;
	if(isr_timing.reset){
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

static inline void isr_timing_exit(uint32_t t_in)
{
	uint32_t run = DWT->CYCCNT - t_in;
	isr_timing.run_last = run;
	if(run < isr_timing.run_min){isr_timing.run_min = run;}
	if(run > isr_timing.run_max){isr_timing.run_max = run;}
	isr_timing.count++;
}
#endif

/* fault_shutdown() is in mcu/stm32f4/platform_f4.c */
/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern CAN_HandleTypeDef hcan1;
extern TIM_HandleTypeDef htim1;
extern UART_HandleTypeDef huart2;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  fault_shutdown();
  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */

  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  fault_shutdown();
  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */
  fault_shutdown();
  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */
  fault_shutdown();
  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */
  fault_shutdown();
  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles TIM1 update interrupt and TIM10 global interrupt.
  */
void TIM1_UP_TIM10_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_UP_TIM10_IRQn 0 */
#ifdef ISR_TIMING
	uint32_t t_in = isr_timing_enter();
#endif
	control_isr();		// control/app.c

	/* Clear the update flag here and leave: HAL_TIM_IRQHandler below spends
	 * about 1.1 us (measured) checking every timer flag to do the same, and
	 * no HAL timer callback is used.  Cleared after control_isr, as the HAL
	 * did, so an overrun still drops the cycle instead of running back to
	 * back; the read-back makes sure the clear has landed before the return */
	TIM1->SR = ~TIM_SR_UIF;
	(void)TIM1->SR;
#ifdef ISR_TIMING
	isr_timing_exit(t_in);
#endif
	return;

  /* USER CODE END TIM1_UP_TIM10_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  /* USER CODE BEGIN TIM1_UP_TIM10_IRQn 1 */
  /* USER CODE END TIM1_UP_TIM10_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */

  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */
  /* Received bytes are handled in HAL_UART_RxCpltCallback (usart.c), so that only
   * real receive events update the FSM - not error interrupts replaying stale data */
  /* USER CODE END USART2_IRQn 1 */
}


/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
