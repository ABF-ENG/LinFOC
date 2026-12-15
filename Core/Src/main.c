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
#include <math.h>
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
#define THETA_OFFSET   0.91f    /* 电角度零点偏移（实测约 52°），固定电压测试标定 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint8_t test_running = 0;
static uint8_t test_fault = 0;
static int test_stage = -1;             /* -2=故障，-1=待机，0=零电压，1..4=测试 */
static uint32_t test_start, t_print, t_adc_alive;
static FOC_CURRENT_Window_t current_window;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void CurrentTest_Stop(void)
{
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_RESET);
    FOC_PWM_Disable();
    test_running = 0;
}

/* 仅用于静态采样诊断；时序由实际毫秒数决定，不由串口发送次数决定。
 * 3 个电压 × 4 个方向，每段 1.0s 通电 + 0.5s 零电压间隔
 * stage 1..12 对应 (电压序号 * 4 + 方向序号 + 1)
 */
static const float kTestVolt[3] = {1.0f, 1.5f, 2.0f};
static const float kTestDir[4][2] = {
    { 1.0f,  0.0f},   /* +alpha */
    {-1.0f,  0.0f},   /* -alpha */
    { 0.0f,  1.0f},   /* +beta  */
    { 0.0f, -1.0f}    /* -beta  */
};

static int CurrentTest_Stage(uint32_t elapsed)
{
    uint32_t step  = elapsed / 1500U;
    uint32_t phase = elapsed % 1500U;

    if (step >= 12U) { return -1; }
    if (phase < 1000U) { return (int)step + 1; }   /* 1..12 有效 */
    return 0;                                      /* 后 500ms 零电压 */
}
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

    /* 注意：MMS[2:0] 必须是 111 才选 OC4REF。
     * 不能写 TIM_CR2_MMS_2|TIM_CR2_MMS_1（那是 110 = OC3REF）。 */
    htim1.Instance->CR2 = (htim1.Instance->CR2 & ~TIM_CR2_MMS) | TIM_TRGO_OC4REF;
  }

  /* 驱动关闭时先启动六路零矢量 PWM，再使能驱动进行零点标定。 */
  HAL_GPIO_WritePin(CAL_GPIO_Port, CAL_Pin, GPIO_PIN_RESET);
  FOC_PWM_Init();
  FOC_PWM_Enable();
  HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
  HAL_Delay(2);
  if (!FOC_CURRENT_Init()) { test_fault = 1; }
  CurrentTest_Stop();
  test_stage = test_fault ? -2 : -1;
  t_print = t_adc_alive = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    alphabeta_t ab = {0.0f, 0.0f};

    if (test_running &&
        HAL_GPIO_ReadPin(FAULT_GPIO_Port, FAULT_Pin) == GPIO_PIN_RESET) {
        test_fault = 1;
    }
    if (now - t_adc_alive >= 50U) { test_fault = 1; }
    if (test_fault) {
        CurrentTest_Stop();
        test_stage = -2;                /* 锁存故障，复位后重新标定 */
    }

    if (Button_Pressed() && !test_fault) {
        if (test_running) {
            CurrentTest_Stop();         /* 测试中再按一次立即停止 */
            test_stage = -1;
        } else {
            FOC_PWM_SetVoltage(ab, 12.0f);
            FOC_PWM_Enable();
            HAL_GPIO_WritePin(DRV_EN_GPIO_Port, DRV_EN_Pin, GPIO_PIN_SET);
            if (FOC_CURRENT_CalibrateZero()) {
                t_adc_alive = HAL_GetTick();
                test_start = HAL_GetTick();
                test_running = 1;
            } else {
                test_fault = 1;
                CurrentTest_Stop();
                test_stage = -2;
            }
        }
    }

    if (test_running) {
        test_stage = CurrentTest_Stage(HAL_GetTick() - test_start);
        if (test_stage < 0) {
            CurrentTest_Stop();         /* 约 18 秒后关驱动和 MOE */
        } else {
            if (test_stage >= 1) {
                int idx = test_stage - 1;
                float v = kTestVolt[idx / 4];
                ab.alpha = v * kTestDir[idx % 4][0];
                ab.beta  = v * kTestDir[idx % 4][1];
            }
            FOC_PWM_SetVoltage(ab, 12.0f);
        }
    }

    now = HAL_GetTick();
    if (now - t_print >= 10U) {
        static float theta_e = 0.0f;
        uint16_t raw;
        abc_t        iabc;
        alphabeta_t  iab;
        qd_t         idq;
        float        ripple, imag;

        t_print = now;
        if (FOC_CURRENT_ReadWindow(&current_window)) { t_adc_alive = now; }
        ripple = current_window.ripple.a;
        if (current_window.ripple.b > ripple) { ripple = current_window.ripple.b; }
        if (current_window.ripple.c > ripple) { ripple = current_window.ripple.c; }

        /* 编码器 → 电角度，再减掉实测的电角度零点偏移（约 52°） */
        if (AS5600_ReadRaw(&raw) == 0) {
            theta_e = (float)raw * FOC_2Pai / FOC_ENC_CPR * (float)FOC_POLE_PAIRS;
        }
        theta_e = FOC_NormalizeAngle(theta_e - THETA_OFFSET);

        iabc = current_window.mean;
        iab  = FOC_Clarke(iabc);
        idq  = FOC_Park(iab, theta_e);
        imag = sqrtf(idq.d * idq.d + idq.q * idq.q);

        /* 12 通道：
         * I0..I2 三相电流(A)  I3 三相和  I4 阶段  I5 纹波
         * I6 iα  I7 iβ  I8 id  I9 iq  I10 电流幅值  I11 电角度 */
        VOFA_Send12(current_window.mean.a, current_window.mean.b, current_window.mean.c,
                    current_window.mean.a + current_window.mean.b + current_window.mean.c,
                    (float)test_stage, ripple,
                    iab.alpha, iab.beta, idq.d, idq.q, imag, theta_e);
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
