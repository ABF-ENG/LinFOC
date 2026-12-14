#include "FOC_CURRENT.h"

#define ZERO_N        2000
#define CUR_ADC_LSB   (3.3f / 4096.0f)      /* 每个 ADC 计数 = 0.806mV */
#define CUR_V_PER_A   (0.026f)              /* 实测标定：约 26mV/A（4V 时 0.157A 反推） */

static volatile uint16_t s_raw[3] = {2048, 2048, 2048};
static float s_zero[3] = {2048.0f, 2048.0f, 2048.0f};

/* 注入组转换完成中断：TIM1 TRGO 每个 PWM 周期触发一次
 * RANK_3 = CH1 = PA1 = IOUTA
 * RANK_2 = CH4 = PA4 = IOUTB
 * RANK_1 = CH5 = PA5 = IOUTC
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        s_raw[0] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);  /* A */
        s_raw[1] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);  /* B */
        s_raw[2] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3);  /* C */
    }
}

/* 零点标定：静止时采 2000 次求平均
 * 注意：调用时电机必须不转、没有输出（PWM 保持 50% 零矢量）
 */
void FOC_CURRENT_Init(void)
{
    uint32_t i;
    uint32_t sa = 0, sb = 0, sc = 0;

    HAL_ADCEx_InjectedStart_IT(&hadc1);
    HAL_Delay(10);

    for (i = 0; i < ZERO_N; i++) {
        sa += s_raw[0];
        sb += s_raw[1];
        sc += s_raw[2];
        HAL_Delay(1);
    }

    s_zero[0] = (float)sa / (float)ZERO_N;
    s_zero[1] = (float)sb / (float)ZERO_N;
    s_zero[2] = (float)sc / (float)ZERO_N;
}

float FOC_CURRENT_GetRaw(int idx)
{
    return (float)s_raw[idx];
}

/* 减零点 → 换算成安培 */
abc_t FOC_CURRENT_Get(void)
{
    abc_t cur;
    float avg;

    cur.a = ((float)s_raw[0] - s_zero[0]) * CUR_ADC_LSB / CUR_V_PER_A;
    cur.b = ((float)s_raw[1] - s_zero[1]) * CUR_ADC_LSB / CUR_V_PER_A;
    cur.c = ((float)s_raw[2] - s_zero[2]) * CUR_ADC_LSB / CUR_V_PER_A;

    /* 三相星形、中性点悬空：ia + ib + ic 必须为 0。
     * 不为 0 说明三路零点有共模误差，减掉平均值实时校正。 */
    avg = (cur.a + cur.b + cur.c) / 3.0f;
    cur.a -= avg;
    cur.b -= avg;
    cur.c -= avg;

    return cur;
}
