#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"


void Error_Handler(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#define htim2 htim2

#define DAC_CHAN1   // Define this if you want to use DAC Channel 1 (PA4)
                    //  instead of Channel 2 (PA5)

#ifdef DAC_CHAN1
    #define DAC1_CHANNEL  DAC1_CHANNEL_1
    #define LD2_Pin       GPIO_PIN_5  // In conflitto con DAC Out2
    #define LD2_GPIO_Port GPIOA       // In conflitto con DAC Out2
#else
    #define DAC1_CHANNEL  DAC1_CHANNEL_2
    #define LD2_Pin       // In conflitto con DAC Out2
    #define LD2_GPIO_Port // In conflitto con DAC Out2
#endif


#define RampTrigger_Pin       GPIO_PIN_10
#define RampTrigger_GPIO_Port GPIOA

#define ADC_Clock_Out_Pin     GPIO_PIN_8
#define ADC_Clock_Out_Port    GPIOA

#define DAC_Clock_Out_Pin     GPIO_PIN_6
#define DAC_Clock_Out_Port    GPIOA


#define RampMinLed_Pin   GPIO_PIN_13
#define RampMaxLed_Pin   GPIO_PIN_14
#define RampStartLed_Pin GPIO_PIN_15

#define RampMinPB_Pin   GPIO_PIN_4
#define RampMaxPB_Pin   GPIO_PIN_5
#define RampStartPB_Pin GPIO_PIN_6

#define RampMinPB_GPIO_Port   GPIOB
#define RampMaxPB_GPIO_Port   GPIOB
#define RampStartPB_GPIO_Port GPIOB

#define RampMinPB_EXTI_IRQn   EXTI4_IRQn
#define RampMaxPB_EXTI_IRQn   EXTI9_5_IRQn
#define RampStartPB_EXTI_IRQn EXTI9_5_IRQn

#define B1_Pin       GPIO_PIN_13
#define B1_GPIO_Port GPIOC

#define USART_TX_Pin       GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin       GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
