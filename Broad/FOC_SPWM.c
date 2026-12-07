#include "FOC_SPWM.h"

void FOC_SPWM_Init(FOC_SPWM_t *s)
{
    s->theta_e     = 0.0f;
    s->freq        = 0.0f;
    s->freq_target = 0.0f;
    s->freq_step   = 0.02f; 
    s->uq          = 1.0f;
    s->vbus        = 12.0f;    /* 先写死，以后接 ADC */
}

void FOC_SPWM_SetTarget(FOC_SPWM_t *s, float rpm)
{
    s->freq_target = rpm * (float)FOC_POLE_PAIRS / 60.0f;
}

void FOC_SPWM_SetVoltage(FOC_SPWM_t *s, float uq_volts)
{
    s->uq = uq_volts;
}

void FOC_SPWM_Step(FOC_SPWM_t *s, float dt)
{
    qd_t        u;
    alphabeta_t u_ab;

    //频率斜坡
    if (s->freq < s->freq_target) {
        s->freq += s->freq_step;
        if (s->freq > s->freq_target) { s->freq = s->freq_target; }
    } else if (s->freq > s->freq_target) {
        s->freq -= s->freq_step;
        if (s->freq < s->freq_target) { s->freq = s->freq_target; }
    }

    /* ---------- ② 角度积分 ---------- */
    s->theta_e += FOC_2Pai * s->freq * dt;
    s->theta_e = FOC_NormalizeAngle(s->theta_e);

    /* ---------- ③ dq → αβ → 三相 ---------- */
    u.d = 0.0f;
    u.q = s->uq;

    u_ab = FOC_Rev_Park(u, s->theta_e);    
    FOC_PWM_SetVoltage(u_ab, s->vbus);  
}