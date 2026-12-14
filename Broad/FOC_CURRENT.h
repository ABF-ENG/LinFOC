#ifndef __FOC_CURRENT_H
#define __FOC_CURRENT_H

#include "main.h"
#include "adc.h"
#include "foc_math.h"

extern volatile uint32_t g_adc_cnt;
#define CUR_ADC_LSB     (3.3f / 4096.0f)   
#define CUR_V_PER_A     (0.010f)              // 4mΩ × 20V/V = 80mV/A（R47 已拆，GAIN 悬空）
#define CUR_A_PER_LSB   (CUR_ADC_LSB / CUR_V_PER_A)//一个计数代表多少安培

static void FOC_CURRENT_ZeroCalib(void);
void FOC_CURRENT_Init(void);
abc_t FOC_CURRENT_Get(void);

/* 读母线电压（V），用常规组 CH8 / PB0 */
float FOC_CURRENT_GetVbus(void);

#endif
