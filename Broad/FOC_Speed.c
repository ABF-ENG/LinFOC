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

    s->kp      = 0.01f;      /* A/(rad/s)，降低外环增益避免与慢电流环振荡 */
    s->ki      = 0.01f;      /* A/(rad/s·s) */
    s->integ   = 0.0f;
    s->iq_max  = 0.15f;      /* 力矩上限 0.15A，让加速更缓 */
    s->iq_cmd  = 0.0f;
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

/* 速度环：只算 iq_cmd（A），由电流环去执行 */
void FOC_SPEED_Step(FOC_SPEED_t *s, float mech_rad, float dt)
{
    float d, err, iq, t, v;

    s->mech_rad = mech_rad;

    /* 过零处理 + 窗口累计 */
    d = wrap_pi(s->mech_rad - s->last_rad) * s->dir;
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

    /* PI：输出电流指令 */
    err = s->target_rad_s - s->speed;
    s->integ += err * dt;

    if (s->integ >  5.0f) { s->integ =  5.0f; }
    if (s->integ < -5.0f) { s->integ = -5.0f; }

    iq = s->kp * err + s->ki * s->integ;
    if (iq >  s->iq_max) { iq =  s->iq_max; }
    if (iq < -s->iq_max) { iq = -s->iq_max; }

    s->iq_cmd = iq;
}
