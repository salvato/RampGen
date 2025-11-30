/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file         stm32f4xx_hal_msp.c
  * @brief        This file provides code for the MSP Initialization
  *               and de-Initialization codes.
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
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern DMA_HandleTypeDef  hdma_dac;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef  hdma_usart2_tx;

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN Define */

/* USER CODE END Define */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN Macro */

/* USER CODE END Macro */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External functions --------------------------------------------------------*/
/* USER CODE BEGIN ExternalFunctions */

/* USER CODE END ExternalFunctions */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */
/**
  * Initializes the Global MSP.
  */
void
HAL_MspInit(void) {
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();

    /* System interrupt init*/
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_0);
}


/**
* @brief DAC MSP Initialization
* @param hdac: DAC handle pointer
* @retval None
*/
void 
HAL_DAC_MspInit(DAC_HandleTypeDef* hdac) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(hdac->Instance==DAC1) {
        /* Peripheral clock enable */
        __HAL_RCC_DAC_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();
        /**DAC GPIO Configuration
            PA4     ------> DAC_OUT1
            PA5     ------> DAC_OUT2
        */
        #ifdef DAC_CHAN1
            GPIO_InitStruct.Pin  = GPIO_PIN_4;
        #else
            GPIO_InitStruct.Pin  = GPIO_PIN_5;
        #endif
        GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        /* DAC DMA Init */
        /* DMA controller clock enable */
        __HAL_RCC_DMA1_CLK_ENABLE();
        
        #ifdef DAC_CHAN1
            hdma_dac.Instance = DMA1_Stream5;
        #else
            hdma_dac.Instance = DMA1_Stream6;
        #endif
        hdma_dac.Init.Channel             = DMA_CHANNEL_7;
        hdma_dac.Init.Direction           = DMA_MEMORY_TO_PERIPH;
        hdma_dac.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma_dac.Init.MemInc              = DMA_MINC_ENABLE;
        hdma_dac.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
        hdma_dac.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
        hdma_dac.Init.Mode                = DMA_CIRCULAR;
        hdma_dac.Init.Priority            = DMA_PRIORITY_HIGH;
        hdma_dac.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        if (HAL_DMA_Init(&hdma_dac) != HAL_OK) {
            Error_Handler();
        }

        #ifdef DAC_CHAN1
            __HAL_LINKDMA(hdac, DMA_Handle1, hdma_dac);
        #else
            __HAL_LINKDMA(hdac, DMA_Handle2, hdma_dac);
        #endif
        /* DAC interrupt Init */
        HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    }
}


/**
* @brief DAC MSP De-Initialization
* @param hdac: DAC handle pointer
* @retval None
*/
void 
HAL_DAC_MspDeInit(DAC_HandleTypeDef* hdac) {
    if(hdac->Instance==DAC1) {
        /* USER CODE BEGIN DAC_MspDeInit 0 */
        /* USER CODE END DAC_MspDeInit 0 */
        /* Peripheral clock disable */
        __HAL_RCC_DAC_CLK_DISABLE();

        #ifdef DAC_CHAN1
            HAL_GPIO_DeInit(GPIOA, GPIO_PIN_4);
            HAL_DMA_DeInit(hdac->DMA_Handle1);
        #else
            HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5);
            HAL_DMA_DeInit(hdac->DMA_Handle2);
        #endif
        /* DAC interrupt DeInit */
        HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
        /* USER CODE BEGIN DAC_MspDeInit 1 */
        /* USER CODE END DAC_MspDeInit 1 */
    }
}


/**
* @brief TIM_Base MSP Initialization
* @param htim_base: TIM_Base handle pointer
* @retval None
*/
void
HAL_TIM_Base_MspInit(TIM_HandleTypeDef* htim_base) {

  if(htim_base->Instance==TIM2) {
      __HAL_RCC_TIM2_CLK_ENABLE();
      HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
      HAL_NVIC_EnableIRQ(TIM2_IRQn);
  }

  if(htim_base->Instance==TIM3) {
      __HAL_RCC_TIM3_CLK_ENABLE();
      HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
      HAL_NVIC_EnableIRQ(TIM3_IRQn);
  }

  if(htim_base->Instance==TIM4) {
      __HAL_RCC_TIM4_CLK_ENABLE();
      HAL_NVIC_SetPriority(TIM4_IRQn, 0, 0);
      HAL_NVIC_EnableIRQ(TIM4_IRQn);
  }

}


/**
* @brief TIM_Base MSP De-Initialization
* @param htim_base: TIM_Base handle pointer
* @retval None
*/
void 
HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef* htim_base) {
  if(htim_base->Instance==TIM2) {
    /* USER CODE BEGIN TIM2_MspDeInit 0 */
    /* USER CODE END TIM2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_TIM2_CLK_DISABLE();

    /* TIM2 interrupt DeInit */
    HAL_NVIC_DisableIRQ(TIM2_IRQn);
    /* USER CODE BEGIN TIM2_MspDeInit 1 */
    /* USER CODE END TIM2_MspDeInit 1 */
  }
}


void 
HAL_TIM_PWM_MspInit(TIM_HandleTypeDef* htim_pwm) {
    if(htim_pwm->Instance==TIM3) {
        __HAL_RCC_TIM3_CLK_ENABLE();
    }
    if(htim_pwm->Instance==TIM4) {
        __HAL_RCC_TIM4_CLK_ENABLE();
    }
}


void 
HAL_TIM_MspPostInit(TIM_HandleTypeDef* htim) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(htim->Instance == TIM3) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        // PA6     ------> TIM3_CH1
        GPIO_InitStruct.Pin       = GPIO_PIN_6;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    }
    if(htim->Instance == TIM4) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        // PB7     ------> TIM4_CH2
        GPIO_InitStruct.Pin       = GPIO_PIN_7;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    }
}


void
HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef* htim_pwm) {
    if(htim_pwm->Instance==TIM3) {
        __HAL_RCC_TIM3_CLK_DISABLE();
    }
    if(htim_pwm->Instance==TIM4) {
        __HAL_RCC_TIM4_CLK_DISABLE();
    }
}


/**
* @brief UART MSP Initialization
* This function configures the hardware resources used in this example
* @param huart: UART handle pointer
* @retval None
*/
void 
HAL_UART_MspInit(UART_HandleTypeDef* huart) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if(huart->Instance==USART2) {
        __HAL_RCC_USART2_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        // PA2     ------> USART2_TX
        // PA3     ------> USART2_RX
        GPIO_InitStruct.Pin       = USART_TX_Pin|USART_RX_Pin;
        GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull      = GPIO_NOPULL;
        GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
        HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

        HAL_NVIC_SetPriority(USART2_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(USART2_IRQn);

// In conflitto con il DAC Canale 2
#ifdef DAC_CHAN1
        // DMA controller clock enable
        __DMA1_CLK_ENABLE();

        // Peripheral DMA init
        hdma_usart2_tx.Instance                 = DMA1_Stream6;
        hdma_usart2_tx.Init.Channel             = DMA_CHANNEL_4;
        hdma_usart2_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
        hdma_usart2_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
        hdma_usart2_tx.Init.MemInc              = DMA_MINC_ENABLE;
        hdma_usart2_tx.Init.PeriphDataAlignment = DMA_MDATAALIGN_BYTE;
        hdma_usart2_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
        hdma_usart2_tx.Init.Mode                = DMA_NORMAL;
        hdma_usart2_tx.Init.Priority            = DMA_PRIORITY_LOW;
        hdma_usart2_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
        HAL_DMA_Init(&hdma_usart2_tx);

        __HAL_LINKDMA(&huart2, hdmatx, hdma_usart2_tx);
#endif
    }
}


/**
* @brief UART MSP De-Initialization
* This function freeze the hardware resources used in this example
* @param huart: UART handle pointer
* @retval None
*/
void 
HAL_UART_MspDeInit(UART_HandleTypeDef* huart) {
    if(huart->Instance==USART2) {
        __HAL_RCC_USART2_CLK_DISABLE();

        // PA2     ------> USART2_TX
        // PA3     ------> USART2_RX
        HAL_GPIO_DeInit(GPIOA, USART_TX_Pin|USART_RX_Pin);

        HAL_NVIC_DisableIRQ(USART2_IRQn);
    }
}
