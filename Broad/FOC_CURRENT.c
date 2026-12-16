#include "FOC_CURRENT.h"
#include "FOC_ILOOP.h"

#define ZERO_N        20000U               /* 20kHz 下约 1 秒的真实转换 */
#define WINDOW_MAX    60000U               /* 防止主循环停住时累加溢出 */
#define CUR_ADC_LSB   (3.3f / 4096.0f)
#define CUR_V_PER_A   (0.08f)               /* 4mOhm x 20；待独立验证 */
#define CUR_A_PER_LSB (CUR_ADC_LSB / CUR_V_PER_A)

/* 三相无中性线，ia+ib+ic 应为 0；去掉三路共同的采样偏置。 */
static void remove_common_mode(abc_t *cur)
{
    float common = (cur->a + cur->b + cur->c) / 3.0f;
    cur->a -= common;
    cur->b -= common;
    cur->c -= common;
}

static volatile uint16_t s_raw[3] = {2048, 2048, 2048};
static float s_zero[3] = {2048.0f, 2048.0f, 2048.0f};
static volatile uint32_t s_sum[3];
static volatile uint32_t s_count;
static volatile uint16_t s_min[3] = {4095, 4095, 4095};
static volatile uint16_t s_max[3];
static volatile float    s_inst[3];      /* 20kHz 电流环用的滤波后瞬时电流（A） */

/* 以下两个辅助函数在短临界区内调用，统计与清空不会拆开一次中断。 */
static void reset_window(void)
{
    int i;
    s_count = 0;
    for (i = 0; i < 3; i++) {
        s_sum[i] = 0;
        s_min[i] = 4095;
        s_max[i] = 0;
    }
}

static uint32_t take_window(float mean[3], uint16_t span[3])
{
    uint32_t primask = __get_PRIMASK();
    uint32_t count, sum[3];
    int i;

    __disable_irq();
    count = s_count;
    for (i = 0; i < 3; i++) {
        sum[i] = s_sum[i];
        span[i] = count ? (uint16_t)(s_max[i] - s_min[i]) : 0;
    }
    reset_window();
    __set_PRIMASK(primask);

    for (i = 0; i < 3; i++) {
        mean[i] = count ? (float)sum[i] / (float)count : 0.0f;
    }
    return count;
}

/* 注入组转换完成中断：TIM1 TRGO 每个 PWM 周期触发一次
 * adc.c 里的注入组顺序：
 *   Rank 1 = CH5 = PA5 = IOUTC
 *   Rank 2 = CH4 = PA4 = IOUTB
 *   Rank 3 = CH1 = PA1 = IOUTA
 * 所以这里必须 RANK_3 -> A、RANK_2 -> B、RANK_1 -> C
 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    uint16_t raw[3];
    int i;
    if (hadc->Instance != ADC1) { return; }

    raw[0] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_3);
    raw[1] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
    raw[2] = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    for (i = 0; i < 3; i++) { s_raw[i] = raw[i]; }

    /* 瞬时电流 + 一阶低通：20kHz、α=0.05 → 时间常数约 1ms */
    for (i = 0; i < 3; i++) {
        float x = ((float)raw[i] - s_zero[i]) * CUR_A_PER_LSB;
        s_inst[i] = s_inst[i] * 0.95f + x * 0.05f;
    }

    /* 每次序列都参与统计，不在串口发送时抽取单个瞬时值。 */
    if (s_count < WINDOW_MAX) {
        for (i = 0; i < 3; i++) {
            s_sum[i] += raw[i];
            if (raw[i] < s_min[i]) { s_min[i] = raw[i]; }
            if (raw[i] > s_max[i]) { s_max[i] = raw[i]; }
        }
        s_count++;
    }

    /* 20kHz 电流环：测电流 → PI → 输出 PWM */
    FOC_ILOOP_ISR();
}

/* ADC 已运行；要求转子静止、PWM 为零矢量、CAL 为低。 */
int FOC_CURRENT_CalibrateZero(void)
{
    uint32_t start, primask;
    float mean[3];
    uint16_t span[3];
    int i;

    HAL_Delay(250);                       /* 丢弃启动/残余电流过渡段 */
    primask = __get_PRIMASK();
    __disable_irq();
    reset_window();
    __set_PRIMASK(primask);

    start = HAL_GetTick();
    while (s_count < ZERO_N) {
        if (HAL_GPIO_ReadPin(FAULT_GPIO_Port, FAULT_Pin) == GPIO_PIN_RESET ||
            HAL_GetTick() - start >= 2000U) { return 0; }
    }
    if (!take_window(mean, span)) { return 0; }
    for (i = 0; i < 3; i++) {
        s_zero[i] = mean[i];
        s_inst[i] = 0.0f;       /* 标定后清滤波器状态 */
    }
    return 1;
}

/* 转子静止，PWM 稳定在三相相同的 50% 占空比，CAL 为低。 */
int FOC_CURRENT_Init(void)
{
    if (HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK) { return 0; }
    return FOC_CURRENT_CalibrateZero();
}

float FOC_CURRENT_GetRaw(int idx)
{
    if (idx < 0 || idx > 2) { return 0.0f; }
    return (float)s_raw[idx];
}

/* 20kHz 电流环使用的滤波后瞬时电流（A） */
abc_t FOC_CURRENT_GetInstant(void)
{
    abc_t cur;
    cur.a = s_inst[0];
    cur.b = s_inst[1];
    cur.c = s_inst[2];
    return cur;
}

/* 减零点 → 换算成安培（不做共模校正，保留原始三相结果以便发现采样异常） */
abc_t FOC_CURRENT_Get(void)
{
    abc_t cur;
    uint16_t raw[3];
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    raw[0] = s_raw[0]; raw[1] = s_raw[1]; raw[2] = s_raw[2];
    __set_PRIMASK(primask);
    cur.a = ((float)raw[0] - s_zero[0]) * CUR_A_PER_LSB;
    cur.b = ((float)raw[1] - s_zero[1]) * CUR_A_PER_LSB;
    cur.c = ((float)raw[2] - s_zero[2]) * CUR_A_PER_LSB;
    remove_common_mode(&cur);

    return cur;
}

int FOC_CURRENT_ReadWindow(FOC_CURRENT_Window_t *out)
{
    float mean[3];
    uint16_t span[3];
    out->samples = take_window(mean, span);
    if (!out->samples) { return 0; }
    out->raw_mean.a = mean[0];
    out->raw_mean.b = mean[1];
    out->raw_mean.c = mean[2];
    out->zero.a = s_zero[0];
    out->zero.b = s_zero[1];
    out->zero.c = s_zero[2];
    out->mean.a = (mean[0] - s_zero[0]) * CUR_A_PER_LSB;
    out->mean.b = (mean[1] - s_zero[1]) * CUR_A_PER_LSB;
    out->mean.c = (mean[2] - s_zero[2]) * CUR_A_PER_LSB;
    remove_common_mode(&out->mean);
    out->ripple.a = (float)span[0] * CUR_A_PER_LSB;
    out->ripple.b = (float)span[1] * CUR_A_PER_LSB;
    out->ripple.c = (float)span[2] * CUR_A_PER_LSB;
    return 1;
}
