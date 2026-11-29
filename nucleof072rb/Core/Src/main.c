/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
//static const uint16_t ADC_SPI_TRANSFER_SIZE = 3U; //wrong for C syntax
static const uint16_t ADC_SPI_TIMEOUT_MS = 100U;
static const uint16_t ADC_MAX_CHANNEL = 3U;
static const uint16_t ADC_MAX_VALUE = 1023U;
static const uint32_t PWM_MIN_PULSE = 3200U;
static const uint32_t PWM_MAX_PULSE = 6400U;
static const uint8_t POT_ADC_CHANNEL = 0U;
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

HAL_StatusTypeDef readAdc(uint8_t channel, uint16_t *adcValue);
uint32_t adcToPulse(uint16_t adcValue);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint16_t adcValue = 0;
    if (readAdc(POT_ADC_CHANNEL, &adcValue) == HAL_OK) {
      uint32_t pulse = adcToPulse(adcValue);
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, pulse);
    } else {
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, PWM_MIN_PULSE);
    }
    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI48;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART2;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


HAL_StatusTypeDef readAdc(uint8_t channel, uint16_t *adcValue) {
  if (channel > ADC_MAX_CHANNEL || adcValue == NULL) {
    return HAL_ERROR;
  }

  //uint8_t txData[ADC_SPI_TRANSFER_SIZE] = {
  uint8_t txData[] = {
    0x01U,
    (uint8_t)((0x08U | channel) << 4),
    0x00U
  };

  //uint8_t rxData[ADC_SPI_TRANSFER_SIZE] = {0};
  uint8_t rxData[sizeof(txData)] = {0};

  // Select ADC using active-low chip select
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);

  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
    &hspi1,
    txData,
    rxData,
	(uint16_t)sizeof(txData), //ADC_SPI_TRANSFER_SIZE,
    ADC_SPI_TIMEOUT_MS);

  // Release ADC chip select
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);

  if (status == HAL_OK) {
    *adcValue = (uint16_t)(((uint16_t)(rxData[1] & 0x03U) << 8) | rxData[2]);
  }
  else {
	    uint8_t errorMsg[] = "SPI transaction failed\r\n";
    HAL_UART_Transmit(
      &huart2,
      errorMsg,
      (uint16_t)(sizeof(errorMsg) - 1U),
      100U);
   }

  return status;
}

uint32_t adcToPulse(uint16_t adcValue) {
  if (adcValue > ADC_MAX_VALUE) {
    adcValue = ADC_MAX_VALUE;
  }

  return PWM_MIN_PULSE +
    ((uint32_t)adcValue * (PWM_MAX_PULSE - PWM_MIN_PULSE))
    / ADC_MAX_VALUE;
}


/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
