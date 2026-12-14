#include "FOC_ILOOP.h"

/* ===== 调试开关 =====
 * 1 = 开环固定电压测试（绕过 PI，直接给 q 轴 2V）
 * 0 = 正常电流闭环
 */
#define ILOOP_TEST   0

/* 把角度归一到 ±180° */
static float wrap_pi(float a)
{
    while (a >  FOC_Pai) { a -= FOC_2Pai; }
    while (a < -FOC_Pai) { a += FOC_2Pai; }
    return a;
}

void FOC_ILOOP_Init(FOC_ILOOP_t *s)
{
    s->theta_e = 0.0f;
    s->id_ref  = 0.0f;
    s->iq_ref  = 0.0f;
    s->id      = 0.0f;
    s->iq      = 0.0f;

    s->kp      = 0.5f;
    s->ki      = 80.0f;
    s->integ_d = 0.0f;
    s->integ_q = 0.0f;
    s->u_max   = 4.0f;
    s->vbus    = 12.0f;
    s->dir     = -1.0f;

    s->ud_out = 0.0f;
    s->uq_out = 0.0f;

    s->theta_offset = 0.0f;
}

// ---------------- 电角度对齐 ----------------
void FOC_ILOOP_Align(FOC_ILOOP_t *s)
{
    qd_t        u;
    alphabeta_t ab, iab;
    abc_t       iabc;
    uint16_t    raw;
    float       phi, theta_meas;
    int         i;

    /* ① 施加电角度 0 的 d 轴电压，把转子吸到对齐位置 */
    u.d = 2.0f;
    u.q = 0.0f;
    ab  = FOC_Rev_Park(u, 0.0f);

    for (i = 0; i < 600; i++) {
        FOC_PWM_SetVoltage(ab, s->vbus);
        HAL_Delay(1);
    }

    /* ② 读编码器，算出电角度零点偏移 */
    if (AS5600_ReadRaw(&raw) != 0) { return; }

    phi        = (float)raw * FOC_2Pai / FOC_ENC_CPR;
    theta_meas = phi * (float)FOC_POLE_PAIRS * s->dir;

    s->theta_offset = wrap_pi(-theta_meas);

    /* ③ 自检：此时 theta_e 应该等于 0。
     *    再给一段 +d 轴电压，若测到的 d 轴电流为负，
     *    说明转子锁在了 180°，补一个 π 修正。 */
    for (i = 0; i < 100; i++) {
        FOC_PWM_SetVoltage(ab, s->vbus);
        HAL_Delay(1);
    }

    iabc = FOC_CURRENT_Get();
    iab  = FOC_Clarke(iabc);

    if (iab.alpha < 0.0f) {
        s->theta_offset = wrap_pi(s->theta_offset + FOC_Pai);
    }
}

void FOC_ILOOP_Step(FOC_ILOOP_t *s, float dt)
{
    static float theta_last = 0.0f;
    abc_t       iabc;
    alphabeta_t iab, uab;
    qd_t        iqd, uqd;
    uint16_t    raw;
    float       ed, eq, d_theta;

    if (AS5600_ReadRaw(&raw) != 0) { return; }

    s->theta_e = (float)raw * FOC_2Pai / FOC_ENC_CPR
               * (float)FOC_POLE_PAIRS * s->dir
               + s->theta_offset;

    s->theta_e = FOC_NormalizeAngle(s->theta_e);

    /* ---- 角度异常跳变保护：一拍内跳超过 90° 电角度就按出错处理 ---- */
    d_theta = wrap_pi(s->theta_e - theta_last);

    if (d_theta >  FOC_Pai * 0.5f || d_theta < -FOC_Pai * 0.5f) {
        s->integ_d = 0.0f;
        s->integ_q = 0.0f;
        s->id = 0.0f;
        s->iq = 0.0f;
        s->ud_out = 0.0f;
        s->uq_out = 0.0f;
        theta_last = s->theta_e;

        uqd.d = 0.0f;
        uqd.q = 0.0f;
        uab = FOC_Rev_Park(uqd, 0.0f);
        FOC_PWM_SetVoltage(uab, s->vbus);
        return;
    }
    theta_last = s->theta_e;

    /* ===== 临时：开环固定电压测试 ===== */
#if ILOOP_TEST
    {
        static uint32_t t2 = 0;

        if (t2 == 0) { t2 = HAL_GetTick(); }

        /* 每 1 秒翻转一次 CAL：500ms 高、500ms 低 */
        if (((HAL_GetTick() - t2) % 1000) < 500) {
            HAL_GPIO_WritePin(CAL_GPIO_Port, CAL_Pin, GPIO_PIN_SET);
        } else {
            HAL_GPIO_WritePin(CAL_GPIO_Port, CAL_Pin, GPIO_PIN_RESET);
        }

        /* 输出零电压：不产生电流，只看采样 */
        uqd.d = 0.0f;
        uqd.q = 0.0f;
        s->ud_out = 0.0f;
        s->uq_out = 0.0f;

        iabc = FOC_CURRENT_Get();
        iab  = FOC_Clarke(iabc);
        iqd  = FOC_Park(iab, s->theta_e);
        s->id = iqd.d;
        s->iq = iqd.q;

        uab = FOC_Rev_Park(uqd, s->theta_e);
        FOC_PWM_SetVoltage(uab, s->vbus);
        return;
    }
#endif

    /* 读电流 → Clarke → Park */
    iabc = FOC_CURRENT_Get();
    iab  = FOC_Clarke(iabc);
    iqd  = FOC_Park(iab, s->theta_e);
    s->id = iqd.d;
    s->iq = iqd.q;

    ed = s->id_ref - s->id;
    eq = s->iq_ref - s->iq;

    {
        float i_lim = s->u_max / s->ki;

        s->integ_d += ed * dt;
        s->integ_q += eq * dt;

        if (s->integ_d >  i_lim) { s->integ_d =  i_lim; }
        if (s->integ_d < -i_lim) { s->integ_d = -i_lim; }
        if (s->integ_q >  i_lim) { s->integ_q =  i_lim; }
        if (s->integ_q < -i_lim) { s->integ_q = -i_lim; }
    }

    uqd.d = s->kp * ed + s->ki * s->integ_d;
    uqd.q = s->kp * eq + s->ki * s->integ_q;

    if (uqd.d >  s->u_max) { uqd.d =  s->u_max; }
    if (uqd.d < -s->u_max) { uqd.d = -s->u_max; }
    if (uqd.q >  s->u_max) { uqd.q =  s->u_max; }
    if (uqd.q < -s->u_max) { uqd.q = -s->u_max; }

    s->ud_out = uqd.d;
    s->uq_out = uqd.q;

    uab = FOC_Rev_Park(uqd, s->theta_e);
    FOC_PWM_SetVoltage(uab, s->vbus);
}
