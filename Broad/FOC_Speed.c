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

    s->kp      = 0.10f;      /* V / (rad/s) */
    s->ki      = 0.01f;
    s->integ   = 0.0f;
    s->uq_max  = 3.0f;
    s->dir     = 1.0f;

    if (AS5600_ReadRaw(&raw) == 0) {
        s->mech_rad = (float)raw * FOC_2Pai / FOC_ENC_CPR;
        s->last_rad = s->mech_rad;
    }
}

void FOC_SPEED_SetTargetRpm(FOC_SPEED_t *s, float rpm)
{
    s->target_rad_s = rpm * FOC_2Pai / 60.0f;    //转/分”换成“弧度/秒
}

float FOC_SPEED_GetRpm(FOC_SPEED_t *s)
{
    return s->speed * 60.0f / FOC_2Pai;
}

void FOC_SPEED_Step(FOC_SPEED_t *s, float dt, float vbus)
{
    uint16_t raw;
    float    d, err, uq, t;
    qd_t     u;
    alphabeta_t ab;

    if (AS5600_ReadRaw(&raw) != 0) {
        return;
    }

    s->mech_rad = (float)raw * FOC_2Pai / FOC_ENC_CPR;

    //过零处理
    d = wrap_pi(s->mech_rad - s->last_rad) * s->dir;
    s->acc_rad += d;
    s->last_rad = s->mech_rad;
    s->cnt++;

   if (s->cnt >= SPEED_WIN) {
        float raw;

        t   = (float)s->cnt * dt;
        raw = s->acc_rad / t;

        //一阶低通
        s->speed = s->speed * 0.8f + raw * 0.2f;

        s->acc_rad = 0.0f;
        s->cnt = 0;
    }

    //PI 控制 
    err = s->target_rad_s - s->speed;
    s->integ += err * dt;

    if (s->integ >  2.0f) { s->integ =  2.0f; }   /* 积分限幅 */
    if (s->integ < -2.0f) { s->integ = -2.0f; }
	
	if (s->target_rad_s >  0.1f && uq < 0.8f)  { uq =  0.8f; }
    if (s->target_rad_s < -0.1f && uq > -0.8f) { uq = -0.8f; }

    uq = s->kp * err + s->ki * s->integ;
    if (uq >  s->uq_max) { uq =  s->uq_max; }
    if (uq < -s->uq_max) { uq = -s->uq_max; }
	
	 s->uq_out = uq; 

    u.d = 0.0f;
    u.q = uq;
    ab  = FOC_Rev_Park(u, s->mech_rad * (float)FOC_POLE_PAIRS * s->dir - THETA_OFFSET);
    FOC_PWM_SetVoltage(ab, vbus);
}