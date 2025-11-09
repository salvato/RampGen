/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
*/
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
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

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern DMA_HandleTypeDef  hdma_adc1;
extern ADC_HandleTypeDef  hadc1;
extern DMA_HandleTypeDef  hdma_dac;
extern DAC_HandleTypeDef  hdac;
extern TIM_HandleTypeDef  htim2;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef  hdma_usart2_tx;

/* USER CODE BEGIN EV */
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void
NMI_Handler(void) {
    while (1) {
    }
}


/**
  * @brief This function handles Hard fault interrupt.
  */
void 
HardFault_Handler(void) {
    while (1) {
    }
}


/**
  * @brief This function handles Memory management fault.
  */
void 
MemManage_Handler(void) {
    while (1) {
    }
}


/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void 
BusFault_Handler(void) {
    while (1) {
    }
}


/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void 
UsageFault_Handler(void) {
    NVIC_SystemReset();
    while (1) {
    }
}


/**
  * @brief This function handles System service call via SWI instruction.
  */
void 
SVC_Handler(void) {
}


/**
  * @brief This function handles Debug monitor.
  */
void 
DebugMon_Handler(void) {
}


/**
  * @brief This function handles Pendable request for system service.
  */
void 
PendSV_Handler(void) {
}


/**
  * @brief This function handles System tick timer.
  */
void 
SysTick_Handler(void) {
    HAL_IncTick();
}


/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles ADC1, ADC2 and ADC3 interrupts.
  */
void 
ADC_IRQHandler(void) {
    HAL_ADC_IRQHandler(&hadc1);
}


/**
  * @brief This function handles TIM2 global interrupt.
  */
void 
TIM2_IRQHandler(void) {
    HAL_TIM_IRQHandler(&htim2);
}


/**
  * @brief This function handles TIM6 global interrupt and DAC1, DAC2 underrun error interrupts.
  */
void 
TIM6_DAC_IRQHandler(void) {
    HAL_DAC_IRQHandler(&hdac);
}


/**
  * @brief This function handles DMA2 stream0 global interrupt (for ADC1).
  */
void 
DMA2_Stream0_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_adc1);
}


/**
  * @brief This function handles DMA DAC Channel1 global interrupt.
  */
void 
DMA1_Stream5_IRQHandler(void) {
    HAL_DMA_IRQHandler(&hdma_dac);
}


/**
  * @brief This function handles DMA DAC Channel2 global interrupt.
  */
void 
DMA1_Stream6_IRQHandler(void) {
#ifdef DAC_CHAN1
    HAL_DMA_IRQHandler(&hdma_usart2_tx);
#else
    HAL_DMA_IRQHandler(&hdma_dac);
#endif
}


/**
  * @brief This function handles EXTI line 4 interrupt.
  */
void
EXTI4_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(RampMinPB_Pin);
}


/**
  * @brief This function handles EXTI line[9:5] interrupts.
  */
void
EXTI9_5_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(RampMaxPB_Pin);
    HAL_GPIO_EXTI_IRQHandler(RampStartPB_Pin);
}


/**
  * @brief This function handles EXTI line[15:10] interrupts.
  */
void 
EXTI15_10_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(B1_Pin);
    //HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_11);
}


/**
  * @brief This function handles USART2 global interrupt.
  */
void
USART2_IRQHandler(void) {
    HAL_UART_IRQHandler(&huart2);
}

