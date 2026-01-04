#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>


// =====================================================================+
// Programma per l'eperimento di misura dei                             |
// "Potenziali Critici dell'atomo di Elio"                              |
//                                                                      |
// Genera una rampa tramite DAC e due segnali di trigger per segnalare: |
// - l'inizio della rampa (Ramp Trigger)                                |
// - il periodico campionamento di un ADC esterno (ADC Trigger)         |
// =====================================================================+


// ==================================================+
// Mappa dei Pin con possibili funzioni in:          |
// "stm32f446re.pdf" tabella 10 pagina 44 e seguenti |
// o tabella 11 pagina 57 e seguenti                 |
// ==================================================+


// ======================================================+
// Per comunicare con il dispositivo tramite porta USB   |
// attraverso il programa "minicom" su Linux:            |
//                                                       |
// $ minicom -D /dev/ttyACM0 -b <BAUD_RATE>              |
// ======================================================+


 
// ========================================================+
//   Modificato main.h per selezionare il canale DAC_CHAN1 |
// ========================================================+



// ===========================================================================+
// Used Pins:                                                                 |
// ===========================================================================+
// PA2  USART2_TX                                (PIN 35 sul connettore CN10) |
// PA3  USART2_RX                                (PIN 37 sul connettore CN10) |
//                                                                            |  
// PA4  DAC_OUT1 Ramp Generator oppure:          (PIN 32 sul connettore CN7)  |   
// PA5  DAC_OUT2 Ramp Generator                  (PIN 11 sul connettore CN10) |
// PA5  LED On Board                             (PIN 11 sul connettore CN10) |
//                                                                            |
// PA10 Ramp Trigger Output                      (PIN 33 sul connettore CN10) |
//                                                                            |
// PB4  Clock Out  for External ADC (TIM3_CH1)   (PIN 27 sul connettore CN10) |
// PB5  Clock Trig for External ADC (TIM3_CH2)   (PIN 29 sul connettore CN10) | <--+
// PB6  Clock Out  for External DAC (TIM4_CH1)   (PIN 17 sul connettore CN10) |    |
// PB7  Clock Trig for External DAC (TIM4_CH2)   (PIN 21 sul connettore CN7)  | <--+ Da connettere insieme
//                                                                            |    |
// PB10 Internal DAC Clock Out Signal (TIM2_CH3) (PIN 25 sul connettore CN10) | <--+
//                                                                            |
// PB13 Ramp Running Led Indicator               (PIN 30 sul connettore CN10) |
// PB14 Ramp At Min Led Indicator                (PIN 28 sul connettore CN10) |
// PB15 Ramp At Max Led Indicator                (PIN 26 sul connettore CN10) |
//                                                                            |
// PC13 Blue Push Button                         (PIN 23 sul connettore CN7)  |
// ===========================================================================+


// ==========================================================+
// Configurazione attuale:                                   |
// ==========================================================+
// DAC  Out1 ==> PA4 Ramp Generator                          |
//                                                           |
// ATTENZIONE:                                               |
//                                                           |
// L'uscita 2 del DAC è connessa a PA5 che è FISICAMENTE     |
// connesso alla serie R31 (510 OHM) --> LD2 --> GND.        |
// A meno di non interrompere il "soldering Bridge"          |
// SB21 (0 Ohm).                                             |
// Questo comporta che il DAC è "caricato" e non riesce      |
// ad erogare tutti i 3.3V che dovrebbe.                     |
//                                                           |
// La scelta tra DAC Out1 e DAC Out2 dipende dalla           |
// definizione di DAC_CHAN1 in "main.h"                      | 
//===========================================================+

//=============================+
// Error Codes                 |
//=============================+
#define ERROR_NONE           0
#define ERROR_DAC_INIT       1
#define ERROR_DAC_CHANNEL    2
#define ERROR_TIM2_INIT      3
#define ERROR_TIM2_START     4
#define ERROR_TIM2_STOP      5
#define ERROR_UART2_INIT     6 
#define ERROR_START_ACQ      7
#define ERROR_STOP_ACQ       8
#define ERROR_UART_TX        9
#define ERROR_UART_RX       10
#define ERROR_UART_CB       11
#define ERROR_UNKNOWN       20
//=============================+

#define HSE_BYPASS
#define WITH_OPTOCOUPLER
#define BAUD_RATE 921600 //9600 //115200 //230400 //921600

//==============================================================================+
// Using the DAC Buffer reduce the output impedance of the DAC output           |
// but reduces the maximum output voltage swing.                                |
// If the DAC output is connected to a high impedance load (e.g. an ADC input)  |
// the buffer can be disabled to have the full output voltage swing (0 - 3.3V)  |
//==============================================================================+
//#define DAC_BUFFERED

//#define DEBUG        // Define this if debugging at low speed
#ifdef DEBUG
    #define RAMP_FREQUENCY  0.5 // Hz
    #define PW_USEC         400 // Pulse Width in microseconds
#else
    #define RAMP_FREQUENCY 20 // Hz
    #define PW_USEC         1 // Pulse Width in microseconds
#endif


//==========================+
// Peripheral Handles       |
//==========================+
DAC_HandleTypeDef  hdac;
DMA_HandleTypeDef  hdma_dac;
TIM_HandleTypeDef  htim2;
TIM_HandleTypeDef  htim3;
TIM_HandleTypeDef  htim4;
UART_HandleTypeDef huart2;
#ifdef DAC_CHAN1
DMA_HandleTypeDef  hdma_usart2_tx; // e' in conflitto con il canale 2 del DAC !!!
#endif


//===============================================+
// Function Prototypes                           |
//===============================================+
void Error_Handler(void);
static void SystemClockHSE_Config(void) ;
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void buildRamp(uint16_t min, uint16_t max);
static void startAcquisition();
static void stopAcquisition();
static void execCommand();

typedef uint8_t bool;
#define false 0
#define true  !false

int errorCode = ERROR_NONE;

#define NS 4096
uint16_t Ramp[NS];      // Output Ramp
uint32_t txBuff[NS];

uint16_t rampMin;
uint16_t rampMax;

__IO bool pbPressed     = false;
__IO bool bCharPresent  = false;
__IO bool bUartReady    = false;


uint8_t outBuff[80];
uint8_t rxBuffer[1];
uint8_t command;


void
buildRamp(uint16_t min, uint16_t max) {
    float factor = (float)(max-min+1)/(float)NS;
    for(int16_t i=0; i<NS; i++) {
        Ramp[i] = (uint16_t)(min+factor*i);
        //Ramp[i] = (uint16_t)(max-factor*i); // Rampa inversa...
    }
}


void
startAcquisition() {
    HAL_TIM_OnePulse_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_OnePulse_Start(&htim4, TIM_CHANNEL_2);

    HAL_GPIO_WritePin(RampTrigger_GPIO_Port, RampTrigger_Pin, GPIO_PIN_RESET);

    if(HAL_DAC_Start_DMA(&hdac, DAC1_CHANNEL, (uint32_t*)Ramp, NS, DAC_ALIGN_12B_R)) {
        errorCode = ERROR_START_ACQ;
        Error_Handler();
    }

    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_UPDATE);
    if(HAL_TIM_Base_Start(&htim2)) {
        errorCode = ERROR_TIM2_START;
        Error_Handler();
    }
}


void
stopAcquisition() {
    HAL_GPIO_WritePin(RampTrigger_GPIO_Port, RampTrigger_Pin, GPIO_PIN_RESET);
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_UPDATE);
    if(HAL_TIM_Base_Stop(&htim2)) {
        errorCode = ERROR_TIM2_STOP;
        Error_Handler();
    }
    if(HAL_DAC_Stop_DMA(&hdac, DAC1_CHANNEL)) {
        errorCode = ERROR_STOP_ACQ;
        Error_Handler();
    }
}


static void
execCommand() {
    //sprintf((char*)outBuff, "%c\n\r", (char)command);
    //HAL_UART_Transmit(&huart2, (uint8_t*)outBuff, strlen((char*)outBuff), 10);
    if(command == 'S') {
        stopAcquisition();
        #ifdef DAC_CHAN1
            HAL_UART_Transmit_DMA(&huart2, (uint8_t*)txBuff, NS*4); // E' in conflitto con il DAC Canale 2 !!!
        #else // DAC_CHAN2
            HAL_UART_Transmit(&huart2, (uint8_t*)txBuff, NS*4, 5000);
        #endif
        buildRamp(rampMin, rampMax);
        startAcquisition();
        HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_SET);
    } // Command "S"

    else if(command == 'R') {
        stopAcquisition();
        buildRamp(rampMin, rampMax);
        startAcquisition();
        HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_SET);
    } // Command "R"

    else if(command == 'A') {
        stopAcquisition();
        buildRamp(rampMin, rampMax);
        startAcquisition();
        HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_SET);
    } // Command "A"

    else if(command == 'M') {
        stopAcquisition();
        buildRamp(rampMax, rampMax);
        startAcquisition();
        HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_RESET);

    } // Command "m"

    else if(command == 'm') {
        stopAcquisition();
        buildRamp(rampMin, rampMin);
        startAcquisition();
        HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_RESET);
    } // Command "m"
}


int 
main(void) {
    HAL_Init();
    // WAITING FOR A STABLE POWER: Power Supply is VERY BAD.
    //HAL_Delay(2000); 

    SystemClockHSE_Config();

    MX_GPIO_Init();
    MX_DMA_Init();
    MX_DAC_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_USART2_UART_Init();

    while(HAL_UART_GetState(&huart2) != HAL_UART_STATE_READY);
    bCharPresent = false;
    if(HAL_UART_Receive_IT(&huart2, (uint8_t *)rxBuffer, 1) != HAL_OK) {
        errorCode = ERROR_UART_RX;
        Error_Handler();
    }

    rampMin = 0;
    rampMax = 4095;
    buildRamp(rampMin, rampMax);

    startAcquisition();
    HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_SET);

    while(true) {
        if(pbPressed) {
            pbPressed = false;
            execCommand();
        }

        if(bCharPresent) {
            bCharPresent = false;
            command = rxBuffer[0];
            execCommand();
            if(HAL_UART_Receive_IT(&huart2, (uint8_t *)rxBuffer, 1) != HAL_OK) {
                errorCode = ERROR_UART_RX;
                Error_Handler();
            }
        }

    } // while(true)
}




static void
MX_DAC_Init(void) {
    DAC_ChannelConfTypeDef sConfig = {0};
    hdac.Instance = DAC1;
    if (HAL_DAC_Init(&hdac) != HAL_OK) {
        errorCode = ERROR_DAC_INIT;
        Error_Handler();
    }
    sConfig.DAC_Trigger          = DAC_TRIGGER_T2_TRGO;
    #ifdef DAC_BUFFERED
        sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
    #else
        sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
    #endif
    #ifdef DAC_CHAN1
        if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK) {
            errorCode = ERROR_DAC_CHANNEL;
            Error_Handler();
        }
    #else
        if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK) {
            errorCode = ERROR_DAC_CHANNEL;
            Error_Handler();
        }
    #endif
}


// Clock per la generazione della rampa e
// genera un segnale di clock su PB10 (TIM2_CH3)
static void
MX_TIM2_Init(void) { 
    // Timer2 is a 32 bit timer
    // Timer2 internal Clock is APB1 Clock
    uint32_t prescalerValue = 1;
    uint32_t clock = HAL_RCC_GetPCLK1Freq()/prescalerValue;
    uint32_t periodValue = (uint32_t)((clock)/(RAMP_FREQUENCY*NS));
    if(periodValue < 2) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
    periodValue -= 1;

    TIM_ClockConfigTypeDef  sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig      = {0};
    TIM_OC_InitTypeDef      sConfig            = {0};

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = prescalerValue;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = periodValue;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    htim2.Init.RepetitionCounter = 0;
    if (HAL_TIM_PWM_Init(&htim2) != HAL_OK) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
    // Configure the PWM channel
    sConfig.OCMode       = TIM_OCMODE_PWM1;
    sConfig.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfig.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfig.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfig.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    sConfig.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfig.Pulse = periodValue / 2; // Set the pulse value for 50% Duty Cycle
    if(HAL_TIM_PWM_ConfigChannel(&htim2, &sConfig, TIM_CHANNEL_3) != HAL_OK) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
    // Start PWM signal generation
    if(HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3) != HAL_OK) {
        errorCode = ERROR_TIM2_INIT;
        Error_Handler();
    }
}


//=======================================================================+
// PWM mode 1: the timer output the ACTIVE   signal when CNT < CCRx and  |
//                       output the INACTIVE signal when CNT > CCRx,     |
//                                                                       |
// PWM mode 2: the timer output the INACTIVE signal when CNT < CCRx and  |
//                       output the ACTIVE   signal when CNT > CCRx,     | 
//                                                                       |
// POLARITY:                                                             |
//      When we set the polarity as HIGH, the ACTIVE signal is HIGH,     |
//      When we set the polarity as LOW   the ACTIVE signal is LOW.      |
//=======================================================================+


// External ADC Sync Pulse
// Genera un impulso con ritardo CCRx = TDelay e di durata ARR-CCRx+1 = TPulse
static void
MX_TIM3_Init(void) { 
    TIM_OnePulse_InitTypeDef sConfig       = {0};

    // Timer3 is a 16 bit timer & internal Clock is APB1 Clock (45MHz)
    uint32_t pulseWidth = PW_USEC; // in us
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    uint32_t prescalerValue = 1;
    uint32_t periodValue = (uint32_t)((clock*pulseWidth)/(prescalerValue*1000000));
    if(periodValue < 2 || periodValue > 65535) {
        Error_Handler();
    }
    periodValue -= 1;

    htim3.Instance               = TIM3;
    htim3.Init.Prescaler         = prescalerValue;
    htim3.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim3.Init.Period            = periodValue;
    htim3.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.RepetitionCounter = 0;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if(HAL_TIM_OnePulse_Init(&htim3, TIM_OPMODE_SINGLE) != HAL_OK) {
        Error_Handler();
    }

    // Configure the Channel 1 in One Pulse mode
    sConfig.OCMode       = TIM_OCMODE_PWM2;
    sConfig.OCPolarity   = TIM_OCPOLARITY_LOW;
    sConfig.Pulse        = 5;
    sConfig.ICPolarity   = TIM_ICPOLARITY_RISING;
    sConfig.ICSelection  = TIM_ICSELECTION_DIRECTTI;
    sConfig.ICFilter     = 0;
    sConfig.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfig.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfig.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    //HAL_TIM_OnePulse_ConfigChannel(TIM_HandleTypeDef *htim, TIM_OnePulse_InitTypeDef *sConfig,
    //                               uint32_t OutputChannel,  uint32_t InputChannel)
    // PB4     ------> TIM3_CH1 (Output)
    // PB5     ------> TIM3_CH2 (Input)
    if(HAL_TIM_OnePulse_ConfigChannel(&htim3, &sConfig, TIM_CHANNEL_1, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
}


// External DAC Sync Pulse
static void
MX_TIM4_Init(void) { 
    TIM_OnePulse_InitTypeDef sConfig       = {0};

    // Timer4 is a 16 bit timer & internal Clock is APB1 Clock (45MHz)
    uint32_t pulseWidth = PW_USEC; // in us
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    uint32_t prescalerValue = 1;
    uint32_t periodValue = (uint32_t)((clock*pulseWidth)/(prescalerValue*1000000));
    if(periodValue < 2 || periodValue > 65535) {
        Error_Handler();
    }
    periodValue -= 1;

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = prescalerValue;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = periodValue;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.RepetitionCounter = 0;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if(HAL_TIM_OnePulse_Init(&htim4, TIM_OPMODE_SINGLE) != HAL_OK) {
        Error_Handler();
    }

    // Configure the Channel 1 in One Pulse mode
    sConfig.OCMode       = TIM_OCMODE_PWM2;
    sConfig.OCPolarity   = TIM_OCPOLARITY_LOW;
    sConfig.Pulse        = 11;
    sConfig.ICPolarity   = TIM_ICPOLARITY_RISING;
    sConfig.ICSelection  = TIM_ICSELECTION_DIRECTTI;
    sConfig.ICFilter     = 0;
    sConfig.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfig.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfig.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    //HAL_TIM_OnePulse_ConfigChannel(TIM_HandleTypeDef *htim, TIM_OnePulse_InitTypeDef *sConfig,
    //                               uint32_t OutputChannel,  uint32_t InputChannel)
    // PB6     ------> TIM4_CH1 (Output)
    // PB7     ------> TIM4_CH2 (Input)
    if(HAL_TIM_OnePulse_ConfigChannel(&htim4, &sConfig, TIM_CHANNEL_1, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
}


static void 
MX_USART2_UART_Init(void) {
    huart2.Instance = USART2;
    huart2.Init.BaudRate     = BAUD_RATE;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK) {
        errorCode = ERROR_UART2_INIT;
        Error_Handler();
    }
}


static void 
MX_DMA_Init(void) {
    __HAL_RCC_DMA1_CLK_ENABLE(); // Used by DAC & UART2
    #ifdef DAC_CHAN1
        // DMA1_Stream5_IRQn interrupt configuration (DAC)
        HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
        // DMA1_Stream6_IRQn interrupt configuration (USART2_TX)  in conflitto col DAC canale 2
        HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 3, 3);
        HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    #else
        // DMA1_Stream6_IRQn interrupt configuration (DAC)
        HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 0, 0);
        HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
    #endif
}


static void
MX_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();

    #ifdef DAC_CHAN1
        HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
        GPIO_InitStruct.Pin   = LD2_Pin;
        GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
        GPIO_InitStruct.Pull  = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
        HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);
    #endif
/*
    // Led Indicators: RampMinLed_Pin, RampMaxLed_Pin, RampStartLed_Pin
    GPIO_InitStruct.Pin   = RampMinLed_Pin | RampMaxLed_Pin | RampStartLed_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOB, RampMinLed_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, RampMaxLed_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, RampStartLed_Pin, GPIO_PIN_RESET);

    // Ramp Trigger Output Pin (RampTrigger_Pin)
    GPIO_InitStruct.Pin   = RampTrigger_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(RampTrigger_GPIO_Port, &GPIO_InitStruct);
    HAL_GPIO_WritePin(RampTrigger_GPIO_Port, RampTrigger_Pin, GPIO_PIN_RESET);

    // ADC Clock Output Pin (ADC_Clock_Out_Pin)
    GPIO_InitStruct.Pin   = ADC_Clock_Out_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(ADC_Clock_Out_Port, &GPIO_InitStruct);
    HAL_GPIO_WritePin(ADC_Clock_Out_Port, ADC_Clock_Out_Pin, GPIO_PIN_RESET);

    // DAC Clock Output Pin (ADC_Clock_Out_Pin)
    GPIO_InitStruct.Pin   = DAC_Clock_Out_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(DAC_Clock_Out_Port, &GPIO_InitStruct);
    HAL_GPIO_WritePin(DAC_Clock_Out_Port, DAC_Clock_Out_Pin, GPIO_PIN_RESET);

    // Ramp Push Buttons: RampMinPB_Pin, RampMaxPB_Pin, RampStartPB_Pin
    GPIO_InitStruct.Pin = RampMinPB_Pin | RampMaxPB_Pin | RampStartPB_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
*/
    // Blue Push Button
    GPIO_InitStruct.Pin  = B1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);
/*
    // EXTI interrupt init
    HAL_NVIC_SetPriority(EXTI4_IRQn, 3, 1);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 3, 1);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
*/
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 1);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}


void 
Error_Handler(void) {
    __disable_irq();
    while(1) {
        #ifdef DAC_CHAN1
                HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
        #else
                HAL_GPIO_WritePin(RampTrigger_GPIO_Port, RampTrigger_Pin, GPIO_PIN_RESET);
        #endif
        for(int x=0; x<400; x++) {
            for(int j=0; j<50000; j++) {
                asm __volatile__ ("nop");
            }
        }

        // Blink slowly
        for(int i=0; i<2*errorCode; i++) {
            #ifdef DAC_CHAN1
                    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            #else
                    HAL_GPIO_TogglePin(RampTrigger_GPIO_Port, RampTrigger_Pin);
            #endif
            for(int x=0; x<200; x++) {
                for(int j=0; j<50000; j++) {
                    asm __volatile__ ("nop");
                }
            }
        }
        #ifdef DAC_CHAN1
                HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
        #else
                HAL_GPIO_WritePin(RampTrigger_GPIO_Port, RampTrigger_Pin, GPIO_PIN_RESET);
        #endif
        for(int x=0; x<400; x++) {
            for(int j=0; j<50000; j++) {
                asm __volatile__ ("nop");
            }
        }
        // Blink rapidly
        for(int i=0; i<10; i++) {
            #ifdef DAC_CHAN1
                    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            #else
                    HAL_GPIO_TogglePin(RampTrigger_GPIO_Port, RampTrigger_Pin);
            #endif
            for(int x=0; x<600; x++) {
                for(int j=0; j<1500; j++) {
                    asm __volatile__ ("nop");
                }
            }
        }
    }
}


#ifdef  USE_FULL_ASSERT
void
assert_failed(uint8_t *file, uint32_t line) {
}
#endif /* USE_FULL_ASSERT */


/// Push Buttons callback
void
HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if(GPIO_Pin == B1_Pin) // On Board Blue Push Button
        command = 'S';
    else if(GPIO_Pin == RampMinPB_Pin)
        command = 'm';
    else if(GPIO_Pin == RampMaxPB_Pin)
        command = 'M';
    else if(GPIO_Pin == RampStartPB_Pin)
        command = 'R';
    else
        return;
    pbPressed = true;
}


void
HAL_UART_TxCpltCallback(UART_HandleTypeDef *UartHandle) {
    /* Set transmission flag: transfer complete*/
    bUartReady = true;
}


void
HAL_UART_RxCpltCallback(UART_HandleTypeDef* UartHandle) {
    bCharPresent = true;
}


void 
HAL_UART_ErrorCallback(UART_HandleTypeDef* UartHandle) {
    errorCode = ERROR_UART_CB;
    Error_Handler();
}


// Trigger sincronismo Rampa
#ifdef DAC_CHAN1
    void
    HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
        #ifdef WITH_OPTOCOUPLER
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin;
        #else
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin << 16U;
        #endif  
        LD2_GPIO_Port->BSRR = (uint32_t)LD2_Pin << 16U;
    }


    void
    HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef *hdac) {
        #ifdef WITH_OPTOCOUPLER
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin << 16U;
        #else
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin;
        #endif  
        LD2_GPIO_Port->BSRR = (uint32_t)LD2_Pin;
    }
#else // DAC_CHAN2
    void
    HAL_DACEx_ConvHalfCpltCallbackCh2(DAC_HandleTypeDef *hdac) {
        #ifdef WITH_OPTOCOUPLER
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin;
        #else
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin << 16U;
        #endif  
    }


    void
    HAL_DACEx_ConvCpltCallbackCh2(DAC_HandleTypeDef *hdac) {
        #ifdef WITH_OPTOCOUPLER
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin << 16U;
        #else
            RampTrigger_GPIO_Port->BSRR = (uint32_t)RampTrigger_Pin;
        #endif  
    }
#endif


// Clock per sincronizzare un ADC e un DAC esterni
void
HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    // This callback is called when TIM2 generate an update interrupt
    // The internal DAC is triggered (internally) by the timer TRGO output
}


/**
  * @brief  System Clock Configuration
  *         The system Clock is configured as follow : 
  *            System Clock source            = PLL (HSE_CRYSTAL or HSE_BYPASS) 
  *            SYSCLK(Hz)                     = 180000000
  *            HCLK(Hz)                       = 180000000
  *            AHB Prescaler                  = 1
  *            APB1 Prescaler                 = 4
  *            APB2 Prescaler                 = 2
  *            HSE Frequency(Hz)              = 8000000
  *            PLL_M                          = 8
  *            PLL_N                          = 360
  *            PLL_P                          = 2
  *            PLL_Q                          = 7
  *            VDD(V)                         = 3.3
  *            Main regulator output voltage  = Scale1 mode
  *            Flash Latency(WS)              = 5
  * @param  None
  * @retval None
  */
void
SystemClockHSE_Config(void) {
    RCC_ClkInitTypeDef RCC_ClkInitStruct;
    RCC_OscInitTypeDef RCC_OscInitStruct;
    HAL_StatusTypeDef ret = HAL_OK;
        
    /* Enable Power Control clock */
    __HAL_RCC_PWR_CLK_ENABLE();
    
    /* The voltage scaling allows optimizing the power consumption when the device is 
        clocked below the maximum system frequency, to update the voltage scaling value 
        regarding system frequency refer to product datasheet.  */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* -1- Select HSI as system clock source to allow modification of the PLL configuration */
    RCC_ClkInitStruct.ClockType    = RCC_CLOCKTYPE_SYSCLK;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
    
    /* -2- Enable HSE Oscillator, select it as PLL source and finally activate the PLL */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    
    #ifdef HSE_CRYSTAL  
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    #elif defined (HSE_BYPASS)
    RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
    #endif /* HSE_CRYSTAL */
    RCC_OscInitStruct.PLL.PLLState  = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM      = 8;
    RCC_OscInitStruct.PLL.PLLN      = 360;
    RCC_OscInitStruct.PLL.PLLP      = RCC_PLLP_DIV2; 
    RCC_OscInitStruct.PLL.PLLQ      = 7;
    RCC_OscInitStruct.PLL.PLLR      = 6;
    if(HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }
    
    /* Activate the OverDrive to reach the 180 MHz Frequency */  
    ret = HAL_PWREx_EnableOverDrive();
    if(ret != HAL_OK) {
            Error_Handler();
    }
    /* Select PLL as system clock source and configure the HCLK, PCLK1 and PCLK2 
        clocks dividers */
    RCC_ClkInitStruct.ClockType      = (RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | 
                                        RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2);
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;  
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;  
    if(HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
    
    /* -4- Optional: Disable HSI Oscillator (if the HSI is no more needed by the application) */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState       = RCC_HSI_OFF;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_NONE;
    if(HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }
}

// End of File
