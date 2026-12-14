/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "FOC_PWM.h"
#include "FOC_SPWM.h"
#include "other.h"
#include "AS5600.h"
#include "FOC_LOOP.h"
#include "FOC_Speed.h"
#include "FOC_CURRENT.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static FOC_SPEED_t spd;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* ---- 把 ADC 触发点从 UPDATE 改到 PWM 峰值附近 ----
   * 中心对齐 PWM1：峰值(CNT≈ARR)时三个低侧 MOS 全导通，分流电阻上才有相电流；
   *               谷点(CNT≈0)时三个高侧全导通，分流电阻上是 0。
   * 用 CH4 的 OC4REF 作 TRGO，CH4 配 PWM2、CCR4=4190，峰值附近产生上升沿。
   */
  {
    TIM_OC_InitTypeDef sOC4 = {0};

    sOC4.OCMode     = TIM_OCMODE_PWM2;
    sOC4.Pulse      = 4190;
    sOC4.OCPolarity = TIM_OCPOLARITY_HIGH;
    HAL_TIM_PWM_ConfigChannel(&htim1, &sOC4, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    htim1.Instance->CR2 = (htim1.Instance->CR2 & ~TIM_CR2_MMS)
                        | TIM_CR2_MMS_2 | TIM_CR2_MMS_1;   /* 111 = OC4REF */
  }

  HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
  HAL_Delay(2);
  FOC_PWM_Init();
  FOC_PWM_Enable();
  FOC_CURRENT_Init();              /* 第一步：只启动 ADC 注入组采样 */
  FOC_SPEED_Init(&spd);
	spd.kp = 0.30f;
	spd.ki = 0.15f;

  FOC_SPEED_SetTargetRpm(&spd, 100.0f);
  uint32_t t_print=0; 
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		abc_t       cur;
		alphabeta_t ab;
		static float th = 0.0f;
		static uint32_t t0 = 0;

		if (t0 == 0) { t0 = HAL_GetTick(); }

		if (HAL_GetTick() - t0 < 5000)
		{
			/* 前 5 秒：旋转磁场，约 1.6Hz 电频率 */
			th += 0.01f;                       /* 每 1ms 加 0.01 rad → 约 1.6Hz */
			if (th > FOC_2Pai) { th -= FOC_2Pai; }

			ab.alpha = 1.5f * FOC_Cos(th);
			ab.beta  = 1.5f * FOC_Sin(th);
		}
		else
		{
			/* 5 秒后：撤掉电压，防止电机持续通电发烫 */
			ab.alpha = 0.0f;
			ab.beta  = 0.0f;
		}
		FOC_PWM_SetVoltage(ab, 12.0f);

		/* 直接显示瞬时三相电流（旋转磁场下不能做长平均，否则波形会被抹平）
		 * 5ms 发一帧：115200 波特率下不超带宽，1.6Hz 正弦仍有约 125 点/周期 */
		if (HAL_GetTick() - t_print >= 5) {
			t_print = HAL_GetTick();
			cur = FOC_CURRENT_Get();
			VOFA_Send3(cur.a, cur.b, cur.c);
		}

		HAL_Delay(1);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
#ifdef USE_FULL_ASSERT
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
