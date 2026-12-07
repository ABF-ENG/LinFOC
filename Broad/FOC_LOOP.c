#include "FOC_LOOP.h"

static float wrap_pi(float a)
{
    while (a >  FOC_Pai) { a -= FOC_2Pai; }
    while (a < -FOC_Pai) { a += FOC_2Pai; }
    return a;
}

void FOC_LOOP_Init(FOC_LOOP_t *s)
{
    uint16_t raw;

    s->kp       = 5.0f;      
    s->uq_max   = 3.0f;      
    s->dir      = 1.0f;  
    s->mech_rad = 0.0f;
    s->elec_rad = 0.0f;

    if (AS5600_ReadRaw(&raw) == 0) {
        s->mech_rad   = (float)raw * FOC_2Pai / FOC_ENC_CPR;//转弧度
        s->target_rad = s->mech_rad;
    }
}

void FOC_LOOP_SetTargetDeg(FOC_LOOP_t *s, float deg)
{
    s->target_rad = deg * FOC_Pai / 180.0f;
}

float FOC_LOOP_GetDeg(FOC_LOOP_t *s)
{
    return s->mech_rad * 180.0f / FOC_Pai;
}

void FOC_LOOP_Step(FOC_LOOP_t *s, float vbus)
{
    uint16_t raw;
    float    err, uq;
    qd_t     u;
    alphabeta_t ab;

    if (AS5600_ReadRaw(&raw) != 0) {
        return;                 
    }

    //实测角度 
    s->mech_rad = (float)raw * FOC_2Pai / FOC_ENC_CPR;
    s->elec_rad = s->mech_rad * (float)FOC_POLE_PAIRS * s->dir;

    err = wrap_pi(s->target_rad - s->mech_rad) * s->dir;

    //比例控制uq
    uq = s->kp * err;
    if (uq >  s->uq_max) { uq =  s->uq_max; }
    if (uq < -s->uq_max) { uq = -s->uq_max; }

    u.d = 0.0f;
    u.q = uq;
    ab  = FOC_Rev_Park(u, s->elec_rad);
    FOC_PWM_SetVoltage(ab, vbus);
}