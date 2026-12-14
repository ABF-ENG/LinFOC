#include "FOC_SPEED.h"

static float wrap_pi(float a)
{
    while (a >  FOC_Pai) { a -= FOC_2Pai; }
    while (a < -FOC_Pai) { a += FOC_2Pai; }
    return a;
}

void FOC_SPEED_Init(FOC_SPEED_t *s)
{
    uint16_t raw;

    s->mech_rad  = 0.0f;
    s->last_rad  = 0.0f;
    s->acc_rad   = 0.0f;
    s->cnt       = 0;
    s->speed     = 0.0f;
    s->target_rad_s = 0.0f;

    s->kp      = 0.05f;      /* 电流模式 A/(rad/s) */
    s->ki      = 0.05f;
    s->integ   = 0.0f;
    s->iq_max  = 0.30f;
    s->iq_cmd  = 0.0f;
    s->uq_out  = 0.0f;
    s->dir     = 1.0f;

    if (AS5600_ReadRaw(&raw) == 0) {
        s->mech_rad = (float)raw * FOC_2Pai / FOC_ENC_CPR;
        s->last_rad = s->mech_rad;
    }
}

void FOC_SPEED_SetTargetRpm(FOC_SPEED_t *s, float rpm)
{
    s->target_rad_s = rpm * FOC_2Pai / 60.0f;    /* 转/分 → 弧度/秒 */
}

float FOC_SPEED_GetRpm(FOC_SPEED_t *s)
{
    return s->speed * 60.0f / FOC_2Pai;
}

/* ---------------- 公共：读编码器、算转速 ---------------- */
static void FOC_SPEED_Measure(FOC_SPEED_t *s, float dt)
{
    uint16_t raw;
    float    d, t, v;

    if (AS5600_ReadRaw(&raw) != 0) {
        return;
    }

    s->mech_rad = (float)raw * FOC_2Pai / FOC_ENC_CPR;

    d = wrap_pi(s->mech_rad - s->last_rad) * s->dir;

    /* 单样本合理性检查：1ms 内超过 0.2rad 机械角就当错误丢弃 */
    if (d > 0.2f || d < -0.2f) {
        d = 0.0f;
    }

    s->acc_rad += d;
    s->last_rad = s->mech_rad;
    s->cnt++;

    if (s->cnt >= SPEED_WIN) {
        t = (float)s->cnt * dt;
        v = s->acc_rad / t;
        s->speed = s->speed * 0.8f + v * 0.2f;   /* 一阶低通 */
        s->acc_rad = 0.0f;
        s->cnt = 0;
    }
}

/* ---------------- 电流模式：输出 iq_cmd ---------------- */
void FOC_SPEED_Step(FOC_SPEED_t *s, float dt)
{
    float err, iq;

    FOC_SPEED_Measure(s, dt);

    err = s->target_rad_s - s->speed;
    s->integ += err * dt;

    if (s->integ >  5.0f) { s->integ =  5.0f; }
    if (s->integ < -5.0f) { s->integ = -5.0f; }

    iq = s->kp * err + s->ki * s->integ;
    if (iq >  s->iq_max) { iq =  s->iq_max; }
    if (iq < -s->iq_max) { iq = -s->iq_max; }

    s->iq_cmd = iq;
}

/* ---------------- 电压模式：输出 uq 并驱动 PWM ---------------- */
void FOC_SPEED_StepVoltage(FOC_SPEED_t *s, float dt, float vbus)
{
    float err, uq;
    qd_t  u;
    alphabeta_t ab;

    FOC_SPEED_Measure(s, dt);

    err = s->target_rad_s - s->speed;
    s->integ += err * dt;

    if (s->integ >  2.0f) { s->integ =  2.0f; }
    if (s->integ < -2.0f) { s->integ = -2.0f; }

    uq = 0.10f * err + 0.01f * s->integ;      /* 电压模式 PI，单位 V */
    if (uq >  3.0f) { uq =  3.0f; }
    if (uq < -3.0f) { uq = -3.0f; }

    s->uq_out = uq;

    u.d = 0.0f;
    u.q = uq;
    ab  = FOC_Rev_Park(u, s->mech_rad * (float)FOC_POLE_PAIRS * s->dir);
    FOC_PWM_SetVoltage(ab, vbus);
}
