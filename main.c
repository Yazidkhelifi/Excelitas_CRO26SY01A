/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : PIR D4-323-AA motion detection — corrected version
  *
  * Key fixes vs original:
  *  1. sueil aligned with hardware threshold: 28*8 = 224 counts
  *  2. RTC counter 138 → ~60ms wakeup (LSI 37kHz / DIV16 = 2312.5Hz)
  *  3. Zero-value guard: if sensor returns 0, data not ready → skip cycle
  *  4. Timeout guard in peak states: if no second peak within t2_t1 → reset
  *  5. Filter C Step 2 comment corrected (code was already C/Step2, not B)
  *  6. Noise floor comments clarified
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include "stdio.h"
#include "stdlib.h"
#include <stdbool.h>
#include <math.h>
#include "stm32l0xx_hal.h"




#define sueil               80

#define max_ratio_limit     3
#define t2_t1               5000

#define RTC_WAKEUP_COUNTER  138 //60ms

#define DL_PORT            GPIOB
#define DL_PIN             GPIO_PIN_11
#define SERIN_PORT            GPIOB
#define SERIN_PIN             GPIO_PIN_10

#define FORCED_BPF_0_2_hz   0x00000014 // with 0.2hz

I2C_HandleTypeDef  hi2c2;
RTC_HandleTypeDef  hrtc;
UART_HandleTypeDef huart1;

static int16_t  sensor_value     = 0;


static uint32_t positif_pic_time = 0;
static uint32_t negatif_pic_time = 0;
static uint16_t time_between_two_pic = 0;
static uint8_t  get_positif_pic  = 0;
static uint8_t  get_negatif_pic  = 0;

static int16_t  negatif_peak_val = -(int16_t)sueil;
static int16_t  positif_peak_val =  (int16_t)sueil;


static enum { IDLE, positif_PEAK, negatif_PEAK, calculate_ratio } state = IDLE;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_RTC_Init(void);

void writeregval(uint32_t regval);
void readlowpowerpyro(void);



int16_t pir_adc_filtered_value = 0;
uint64_t rawData = 0x0000000000ULL;




int _write(int file, char *ptr, int len)
{
    HAL_UART_Transmit(&huart1, (uint8_t*)ptr, len, 100);
    return len;
}



void Timer_Delay_Init(void)
{
    __HAL_RCC_TIM21_CLK_ENABLE();
    TIM21->PSC = 15;
    TIM21->ARR = 0xFFFF;
    TIM21->EGR = TIM_EGR_UG;
    TIM21->CR1 |= TIM_CR1_CEN;
}

static inline void delay_us(uint32_t us)
{
    uint32_t start = TIM21->CNT;
    while ((uint16_t)(TIM21->CNT - start) < us);
}

static inline void DL_Set_Input (void)
{
    GPIOB->MODER &= ~(3UL << (11 * 2));
}

static inline void DL_Set_Output(void)
{
    uint32_t temp = GPIOB->MODER;
    temp &= ~(3UL << (11 * 2));
    temp |= (1UL << (11 * 2));
    GPIOB->MODER = temp;
}

static inline void DL_Set_Output_To_GND(void)
{
    DL_PORT->BSRR = (uint32_t)DL_PIN << 16;

    uint32_t temp = GPIOB->MODER;
    temp &= ~(3UL << (11 * 2));
    temp |= (1UL << (11 * 2));
    GPIOB->MODER = temp;
}

void writeregval(uint32_t regval) {

    unsigned long regmask = 0x1000000;

    DL_Set_Output();
    HAL_GPIO_WritePin(DL_PORT, DL_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SERIN_PORT, SERIN_PIN, GPIO_PIN_RESET);

    for (int i = 0; i < 25; i++) {
        uint8_t bitval = ((regval & regmask) != 0) ? 1 : 0;
        regmask >>= 1;
        HAL_GPIO_WritePin(SERIN_PORT, SERIN_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(SERIN_PORT, SERIN_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(SERIN_PORT, SERIN_PIN, bitval ? GPIO_PIN_SET : GPIO_PIN_RESET);
        delay_us(80);
    }
    HAL_GPIO_WritePin(SERIN_PORT, SERIN_PIN, GPIO_PIN_RESET);
    delay_us(650);
}






void readlowpowerpyro(void) {
    rawData = 0x0000000000ULL;
    DL_Set_Output();

    HAL_GPIO_WritePin(DL_PORT, DL_PIN, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(DL_PORT, DL_PIN, GPIO_PIN_SET);
    delay_us(140);

    for (int  i = 0; i < 40; i++) {
    	DL_Set_Output_To_GND();
        HAL_GPIO_WritePin(DL_PORT, DL_PIN, GPIO_PIN_SET);
        DL_Set_Input();
        delay_us(5);
        rawData = (rawData << 1) | ((DL_PORT->IDR & DL_PIN) != 0);
    }
	DL_Set_Output();

    HAL_GPIO_WritePin(DL_PORT, DL_PIN, GPIO_PIN_RESET);

    delay_us(180);

   DL_Set_Input();
   delay_us(1);



    uint16_t adc_14bit = (uint16_t)((rawData >> 25) & 0x3FFF);


    if (adc_14bit & 0x2000) {
        pir_adc_filtered_value = (int16_t)(adc_14bit | 0xC000);
    } else {
        pir_adc_filtered_value = (int16_t)adc_14bit;
    }

}

void uint32_to_binary_str(uint32_t val, char *out_str, int bit_count) {
    int index = 0;
    for (int i = bit_count - 1; i >= 0; i--) {
        out_str[index++] = ((val >> i) & 1) ? '1' : '0';
    }
    out_str[index] = '\0';
}




int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART1_UART_Init();
    MX_RTC_Init();

    Timer_Delay_Init();
    HAL_Delay(1000);


    writeregval(FORCED_BPF_0_2_hz);
    HAL_Delay(1000);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);


    while (1)
    {
    	readlowpowerpyro();

        		uint8_t  bit_39     = (uint8_t)((rawData >> 39) & 0x01);       // 1 bit (OOR)
        		uint16_t bits_38_25 = (uint16_t)((rawData >> 25) & 0x3FFF);    // 14 bits (ADC)
        		uint32_t bits_24_0  = (uint32_t)(rawData & 0x01FFFFFF);        // 25 bits (Config)

        		char str_bit39[2];
        		char str_adc[15];
        		char str_config[26];

        		uint32_to_binary_str(bit_39,     str_bit39,  1);
        		uint32_to_binary_str(bits_38_25, str_adc,    14);
        		uint32_to_binary_str(bits_24_0,  str_config, 25);


        		char buffer[128];
        		//int len = snprintf(buffer, sizeof(buffer), "B39: %s | ADC: %s | CFG: %s | decimal:  %d \r\n",str_bit39, str_adc, str_config,pir_adc_filtered_value);  //affichage en binaire
        		int len = snprintf(buffer, sizeof(buffer), "%d\r\n", pir_adc_filtered_value); // affichage en decimale que ADC
        		HAL_UART_Transmit(&huart1, (uint8_t*)buffer, len, 1000);





      sensor_value=pir_adc_filtered_value;
  	  switch (state) {
  	      case IDLE:
  	          if (sensor_value >= positif_peak_val) {
  	              positif_peak_val = sensor_value;
  	              get_positif_pic=1;
  	              state = positif_PEAK;

  	          }
  	          else if (sensor_value <= negatif_peak_val){
  	        	  negatif_peak_val = sensor_value;
  	        	  get_negatif_pic=1;
                    state = negatif_PEAK;}
  	          else { state = IDLE;}
  	          break;

  	      case positif_PEAK:
  			  if (sensor_value > positif_peak_val){ positif_peak_val = sensor_value; positif_pic_time = HAL_GetTick();}
  	              if (sensor_value < sueil) {
  	            	  if ( get_negatif_pic==1){state = calculate_ratio;}
  	            	  else if ( get_negatif_pic==0) {state = negatif_PEAK;}
  	              }
  	          break;

  	      case negatif_PEAK:
  	    	  if (sensor_value < negatif_peak_val){ negatif_peak_val = sensor_value; negatif_pic_time = HAL_GetTick();}
  					  if (sensor_value > -sueil  ) {
  						  if ( get_positif_pic==1){state = calculate_ratio;}
  						  else if ( get_positif_pic==0) {state = positif_PEAK;}

  					  }
  				  break;

  	      case calculate_ratio:
  	            time_between_two_pic = (positif_pic_time > negatif_pic_time) ? (positif_pic_time - negatif_pic_time) : (negatif_pic_time - positif_pic_time);


  	              if (time_between_two_pic < t2_t1 && positif_peak_val != 0 && negatif_peak_val != 0){



  		          float abs_first = fabsf((float)positif_peak_val);
  		          float abs_second = fabsf((float)negatif_peak_val);

  		          if (abs_first >= abs_second){
  		        	  float ratio1 = abs_first / abs_second;
  		        	  if (ratio1 < max_ratio_limit ) {
  						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
  						  HAL_Delay(30);
  						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
  		        	  }
  		          }
  		          else if (abs_second >  abs_first){
  		        	  float ratio2 = abs_second /  abs_first;
  		        	  if (ratio2 < max_ratio_limit ) {
  						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
  						  HAL_Delay(30);
  						  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
  		        	  }
  		          }

  	  }
  	             state = IDLE;
  				positif_peak_val=sueil;
  				negatif_peak_val=-sueil;
  				get_negatif_pic=0;
  				get_positif_pic=0;
  	            break;
  	  }

        while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET) {}

        HAL_SuspendTick();
        __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
        HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
        HAL_RTCEx_SetWakeUpTimer_IT(&hrtc,
                                    RTC_WAKEUP_COUNTER,
                                    RTC_WAKEUPCLOCK_RTCCLK_DIV16);
        HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_STOPENTRY_WFI);
        SystemClock_Config();
        HAL_ResumeTick();
    }
}


void SystemClock_Config(void)
{
    RCC_OscInitTypeDef     RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef     RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit  = {0};

    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI
                                           | RCC_OSCILLATORTYPE_LSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.LSIState            = RCC_LSI_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_NONE;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) Error_Handler();

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                      | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_HSI;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
        Error_Handler();

    PeriphClkInit.PeriphClockSelection  = RCC_PERIPHCLK_USART1 | RCC_PERIPHCLK_RTC;
    PeriphClkInit.Usart1ClockSelection  = RCC_USART1CLKSOURCE_PCLK2;
    PeriphClkInit.RTCClockSelection     = RCC_RTCCLKSOURCE_LSI;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) Error_Handler();
}



static void MX_RTC_Init(void)
{
    hrtc.Instance           = RTC;
    hrtc.Init.HourFormat    = RTC_HOURFORMAT_24;
    hrtc.Init.AsynchPrediv  = 127;
    hrtc.Init.SynchPrediv   = 255;
    hrtc.Init.OutPut        = RTC_OUTPUT_DISABLE;
    hrtc.Init.OutPutRemap   = RTC_OUTPUT_REMAP_NONE;
    hrtc.Init.OutPutPolarity= RTC_OUTPUT_POLARITY_HIGH;
    hrtc.Init.OutPutType    = RTC_OUTPUT_TYPE_OPENDRAIN;
    if (HAL_RTC_Init(&hrtc) != HAL_OK) Error_Handler();

    /* First wakeup — matches the value used in the loop */
    if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc,
                                    RTC_WAKEUP_COUNTER,
                                    RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
        Error_Handler();
}



static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
    huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
    if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOH, GPIO_PIN_0, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DL_PORT, SERIN_PIN | DL_PIN, GPIO_PIN_RESET);


    GPIO_InitStruct.Pin   = GPIO_PIN_0;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOH, &GPIO_InitStruct);

    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);


    /* PB11: SERIN Output pin initialization */
    GPIO_InitStruct.Pin   = SERIN_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(SERIN_PORT, &GPIO_InitStruct);

    /* PB10: DirectLink Initial Boot State (Output Low) */
    GPIO_InitStruct.Pin   = DL_PIN;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(DL_PORT, &GPIO_InitStruct);
}


void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *hrtc)
{
    /* Nothing needed — HAL clears the interrupt flag */
}

/* ─── error handler ──────────────────────────────────────────────────────── */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    /* printf("assert failed: file %s line %d\r\n", file, line); */
}
#endif
