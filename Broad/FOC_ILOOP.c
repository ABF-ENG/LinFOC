#include "FOC_ILOOP.h"
#include "FOC_CURRENT.h"

FOC_ILOOP_t g_iloop;

void FOC_ILOOP_Init(void)
{
    g_iloop.theta_e = 0.0f;
    g_iloop.omega_e = 0.0f;
    g_iloop.id_ref  = 0.0f;
    g_iloop.iq_ref  = 0.0f;
    g_iloop.id      = 0.0f;
    g_iloop.iq      = 0.0f;

    g_iloop.kp      = 0.01f;         /* V/A */
    g_iloop.ki      = 40.0f;        /* V/(A·s) */
    g_iloop.u_max   = 3.0f;         /* 电压限幅 V */
    g_iloop.integ_d = 0.0f;
    g_iloop.integ_q = 0.0f;
    g_iloop.ud_out  = 0.0f;
    g_iloop.uq_out  = 0.0f;
    g_iloop.vbus    = 12.0f;
    g_iloop.enable  = 0;
}

void FOC_ILOOP_SetAngle(float theta_e)
{
    g_iloop.theta_e = theta_e;
}

void FOC_ILOOP_SetSpeed(float omega_e)
{
    g_iloop.omega_e = omega_e;
}

void FOC_ILOOP_SetRef(float id_ref, float iq_ref)
{
    g_iloop.id_ref = id_ref;
    g_iloop.iq_ref = iq_ref;
}

void FOC_ILOOP_Start(float id_ref, float iq_ref)
{
    g_iloop.id_ref  = id_ref;
    g_iloop.iq_ref  = iq_ref;
    g_iloop.integ_d = 0.0f;
    g_iloop.integ_q = 0.0f;
    g_iloop.ud_out  = 0.0f;
    g_iloop.uq_out  = 0.0f;
    g_iloop.enable  = 1;
}

void FOC_ILOOP_Stop(void)
{
    g_iloop.enable  = 0;
    g_iloop.ud_out  = 0.0f;
    g_iloop.uq_out  = 0.0f;
}

/* 电流环中断服务：在 ADC 注入转换完成中断里调用（20kHz）
 * 注意：theta_e 由主循环 1ms 更新一次，静态测试足够；
 *       等高转速时再改成在中断内用速度外推角度。
 */
void FOC_ILOOP_ISR(void)
{
    abc_t       iabc;
    alphabeta_t iab, uab;
    qd_t        iqd, uqd;
    float       ed, eq, lim;
    const float dt = 0.00005f;      /* 1/20kHz */

    if (!g_iloop.enable) { return; }

    iabc = FOC_CURRENT_GetInstant();
    iab  = FOC_Clarke(iabc);
    iqd  = FOC_Park(iab, g_iloop.theta_e);

    g_iloop.id = iqd.d;
    g_iloop.iq = iqd.q;

    ed = g_iloop.id_ref - g_iloop.id;
    eq = g_iloop.iq_ref - g_iloop.iq;

    g_iloop.integ_d += ed * dt;
    g_iloop.integ_q += eq * dt;

    /* 积分限幅：积分项单独不能超过输出电压限幅，避免饱和卡死 */
    lim = g_iloop.u_max / g_iloop.ki;
    if (g_iloop.integ_d >  lim) { g_iloop.integ_d =  lim; }
    if (g_iloop.integ_d < -lim) { g_iloop.integ_d = -lim; }
    if (g_iloop.integ_q >  lim) { g_iloop.integ_q =  lim; }
    if (g_iloop.integ_q < -lim) { g_iloop.integ_q = -lim; }

    uqd.d = g_iloop.kp * ed + g_iloop.ki * g_iloop.integ_d;
    uqd.q = g_iloop.kp * eq + g_iloop.ki * g_iloop.integ_q;

    if (uqd.d >  g_iloop.u_max) { uqd.d =  g_iloop.u_max; }
    if (uqd.d < -g_iloop.u_max) { uqd.d = -g_iloop.u_max; }
    if (uqd.q >  g_iloop.u_max) { uqd.q =  g_iloop.u_max; }
    if (uqd.q < -g_iloop.u_max) { uqd.q = -g_iloop.u_max; }

    g_iloop.ud_out = uqd.d;
    g_iloop.uq_out = uqd.q;

    uab = FOC_Rev_Park(uqd, g_iloop.theta_e);
    FOC_PWM_SetVoltage(uab, g_iloop.vbus);

    /* 角度外推：20kHz 每拍前进 ω×dt，补偿主循环 1ms 角度更新滞后
     * 主循环每 1ms 会用最新编码器角度覆盖一次，不会累积漂移。 */
    g_iloop.theta_e += g_iloop.omega_e * dt;
    if (g_iloop.theta_e >= FOC_2Pai) { g_iloop.theta_e -= FOC_2Pai; }
    if (g_iloop.theta_e <  0.0f)     { g_iloop.theta_e += FOC_2Pai; }
}
