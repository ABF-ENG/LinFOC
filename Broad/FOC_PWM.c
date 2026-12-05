#include "FOC_PWM.h"

//ARR
static uint32_t s_period = 4200;

static float clampf(float x, float lo, float hi)
{
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

//CCR = duty× ARR
//初始化：启动六路 + 开 MOE
void FOC_PWM_Init(void)
{
    s_period = __HAL_TIM_GET_AUTORELOAD(FOC_PWM_TIM);

    /* 先摆成零矢量（50%），再启动通道 */
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_1, s_period / 2);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_2, s_period / 2);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_3, s_period / 2);

    HAL_TIM_PWM_Start(FOC_PWM_TIM, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(FOC_PWM_TIM, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(FOC_PWM_TIM, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(FOC_PWM_TIM, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(FOC_PWM_TIM, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(FOC_PWM_TIM, TIM_CHANNEL_3);
}

void FOC_PWM_Enable(void)
{
    __HAL_TIM_MOE_ENABLE(FOC_PWM_TIM);
}

void FOC_PWM_Disable(void)
{
    __HAL_TIM_MOE_DISABLE(FOC_PWM_TIM);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_3, 0);
}

void FOC_PWM_SetDuty(abc_t duty)
{
    uint32_t da, db, dc;

	//加0.5是为了4舍5入
    da = (uint32_t)(clampf(duty.a, 0.0f, 1.0f) * (float)s_period + 0.5f);
    db = (uint32_t)(clampf(duty.b, 0.0f, 1.0f) * (float)s_period + 0.5f);
    dc = (uint32_t)(clampf(duty.c, 0.0f, 1.0f) * (float)s_period + 0.5f);

    if (da > s_period) { da = s_period; }
    if (db > s_period) { db = s_period; }
    if (dc > s_period) { dc = s_period; }

    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_1, da);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_2, db);
    __HAL_TIM_SET_COMPARE(FOC_PWM_TIM, TIM_CHANNEL_3, dc);
}

// αβ 电压 → 三相占空比
void FOC_PWM_SetVoltage(alphabeta_t u_ab, float vbus)
{
    abc_t u3;
    abc_t duty;

    if (vbus < FOC_VBUS_MIN) {
        duty.a = 0.5f;
        duty.b = 0.5f;
        duty.c = 0.5f;
        FOC_PWM_SetDuty(duty);
        return;
    }

    u3 = FOC_Rev_Clarke(u_ab);

    //先算出单相电压是母线电压的百分之多少，加上0.5是为了抬升到正数 
    duty.a = 0.5f + u3.a / vbus;
    duty.b = 0.5f + u3.b / vbus;
    duty.c = 0.5f + u3.c / vbus;

    /* 夹到安全边界，留死区余量 */
    duty.a = clampf(duty.a, FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);
    duty.b = clampf(duty.b, FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);
    duty.c = clampf(duty.c, FOC_PWM_DUTY_MIN, FOC_PWM_DUTY_MAX);

    FOC_PWM_SetDuty(duty);
}