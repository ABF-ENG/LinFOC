#include "FOC_CURRENT.h"

#define ZERO_N   2000

static uint16_t s_raw[3]  = {2048, 2048, 2048};
static float    s_zero[3] = {2048.0f, 2048.0f, 2048.0f};
static float s_filt[3] = {2048.0f, 2048.0f, 2048.0f};
volatile uint32_t g_adc_cnt;
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1) {
        s_raw[0] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3); 
        s_raw[1] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);  
        s_raw[2] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);

		s_filt[0] = s_filt[0] * 0.95f + (float)s_raw[0] * 0.05f;
		s_filt[1] = s_filt[1] * 0.95f + (float)s_raw[1] * 0.05f;
		s_filt[2] = s_filt[2] * 0.95f + (float)s_raw[2] * 0.05f;
		g_adc_cnt++;
    }
}


//标零点，2000次取平均
static void FOC_CURRENT_ZeroCalib(void)
{
    uint32_t i;
    uint32_t sa = 0, sb = 0, sc = 0;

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

void FOC_CURRENT_Init(void)
{
    HAL_ADCEx_InjectedStart_IT(&hadc1);  
    HAL_Delay(10);                     
    FOC_CURRENT_ZeroCalib();            
}

abc_t FOC_CURRENT_Get(void)
{
    abc_t cur;

    cur.a = ((float)s_filt[0] - s_zero[0]) * CUR_A_PER_LSB;
    cur.b = ((float)s_filt[1] - s_zero[1]) * CUR_A_PER_LSB;
    cur.c = ((float)s_filt[2] - s_zero[2]) * CUR_A_PER_LSB;

    return cur;
}
/* 读母线电压（V）：常规组 Rank1 = CH8 = PB0
 * 分压 124k / 4.7k，Vbus = adc × 0.02207
 */
float FOC_CURRENT_GetVbus(void)
{
    uint32_t raw = 0;

    HAL_ADC_Start(&hadc1);

    if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) {
        raw = HAL_ADC_GetValue(&hadc1);
    }

    /* 把剩下的 rank 跑完，避免残留 */
    HAL_ADC_PollForConversion(&hadc1, 5);
    HAL_ADC_PollForConversion(&hadc1, 5);

    HAL_ADC_Stop(&hadc1);

    return (float)raw * 0.02207f;
}