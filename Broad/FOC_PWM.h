#ifndef FOC_PWM_H
#define FOC_PWM_H

#include "stm32f4xx_hal.h"
#include "main.h"
#include "tim.h"
#include "FOC_math.h"

extern TIM_HandleTypeDef htim1;
#define FOC_PWM_TIM       (&htim1)
#define FOC_PWM_FREQ_HZ   20000.0f  //周期频率

#define FOC_PWM_DUTY_MIN  0.02f     /* 留 2% 给死区，不让任何一相顶到 0 */
#define FOC_PWM_DUTY_MAX  0.98f

#define FOC_VBUS_MIN      6.0f      // 母线电压下限


void FOC_PWM_Init(void);
void FOC_PWM_Enable(void);
void FOC_PWM_Disable(void);
void FOC_PWM_SetDuty(abc_t duty);
void FOC_PWM_SetVoltage(alphabeta_t u_ab, float vbus);
#endif