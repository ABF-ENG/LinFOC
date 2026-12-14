#include "FOC_CURRENT.h"

static volatile uint16_t s_raw[3] = {2048, 2048, 2048};

/* 注入组转换完成中断：TIM1 TRGO 每个 PWM 周期触发一次
 * RANK_3 = CH1 = PA1 = IOUTA
 * RANK_2 = CH4 = PA4 = IOUTB
 * RANK_1 = CH5 = PA5 = IOUTC
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        s_raw[0] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3);  /* A */
        s_raw[1] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);  /* B */
        s_raw[2] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);  /* C */
    }
}

void FOC_CURRENT_Init(void)
{
    HAL_ADCEx_InjectedStart_IT(&hadc1);
}

float FOC_CURRENT_GetRaw(int idx)
{
    return (float)s_raw[idx];
}
