#include "FOC_ILOOP.h"
#include "FOC_CURRENT.h"

FOC_ILOOP_t g_iloop;

/* 只用于低速遥测的窗口均值，不参与控制反馈。 */
static volatile float s_telem_sum[4];
static volatile uint32_t s_telem_count;
static volatile uint16_t s_near_limit_count;
#define U_VECTOR_STOP_RATIO  (0.90f)
#define U_VECTOR_STOP_CYCLES (200U) /* 20kHz 下连续 10ms */

void FOC_ILOOP_Init(void)
{
    /* 打开 DWT 周期计数器：168MHz 计数，用于微秒级角度差分测速 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    g_iloop.theta_e = 0.0f;
    g_iloop.omega_e = 0.0f;
    g_iloop.id_ref  = 0.0f;
    g_iloop.iq_ref  = 0.0f;
    g_iloop.id      = 0.0f;
    g_iloop.iq      = 0.0f;

    g_iloop.kp      = 0.01f;        /* V/A */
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
    static float previous_angle;
    static uint32_t previous_cycles;
    static uint8_t have_previous;
    uint32_t now = DWT->CYCCNT;

    if (have_previous) {
        uint32_t elapsed = now - previous_cycles;
        if (elapsed > 0U) {
            float dt = (float)elapsed / 168000000.0f;   /* CPU 168MHz */
            float delta = theta_e - previous_angle;
            float measured_omega;
            if (delta > FOC_Pai) { delta -= FOC_2Pai; }
            if (delta < -FOC_Pai) { delta += FOC_2Pai; }
            measured_omega = delta / dt;
            /* 丢弃异常角速度估计，避免偶发读数跳变污染预测。 */
            if (measured_omega > 3000.0f) { measured_omega = 3000.0f; }
            if (measured_omega < -3000.0f) { measured_omega = -3000.0f; }
            g_iloop.omega_e = 0.75f * g_iloop.omega_e + 0.25f * measured_omega;
        }
    } else {
        have_previous = 1U;
    }
    previous_angle = theta_e;
    previous_cycles = now;
    g_iloop.theta_e = theta_e;
}

void FOC_ILOOP_Start(float id_ref, float iq_ref)
{
    g_iloop.id_ref  = id_ref;
    g_iloop.iq_ref  = iq_ref;
    g_iloop.integ_d = 0.0f;
    g_iloop.integ_q = 0.0f;
    g_iloop.ud_out  = 0.0f;
    g_iloop.uq_out  = 0.0f;
    g_iloop.omega_e = 0.0f;
    s_telem_sum[0] = s_telem_sum[1] = s_telem_sum[2] = s_telem_sum[3] = 0.0f;
    s_telem_count = 0;
    s_near_limit_count = 0U;
    g_iloop.enable  = 1;
}

void FOC_ILOOP_Stop(void)
{
    g_iloop.enable  = 0;
    g_iloop.ud_out  = 0.0f;
    g_iloop.uq_out  = 0.0f;
    g_iloop.omega_e = 0.0f;
    s_telem_sum[0] = s_telem_sum[1] = s_telem_sum[2] = s_telem_sum[3] = 0.0f;
    s_telem_count = 0;
}

/* 电流环中断服务：在 ADC 注入转换完成中断里调用（20kHz）。
 * 主循环用编码器校正角度与电角速度，中断内按电角速度外推。
 */
int FOC_ILOOP_ReadTelemetry(FOC_ILOOP_Telemetry_t *out)
{
    uint32_t primask = __get_PRIMASK();
    uint32_t count;
    float sum[4];
    int i;

    __disable_irq();
    count = s_telem_count;
    for (i = 0; i < 4; i++) { sum[i] = s_telem_sum[i]; s_telem_sum[i] = 0.0f; }
    s_telem_count = 0;
    __set_PRIMASK(primask);

    out->samples = count;
    if (count) {
        out->id = sum[0] / (float)count;
        out->iq = sum[1] / (float)count;
        out->ud = sum[2] / (float)count;
        out->uq = sum[3] / (float)count;
    } else {
        out->id = g_iloop.id; out->iq = g_iloop.iq;
        out->ud = g_iloop.ud_out; out->uq = g_iloop.uq_out;
    }
    return count != 0U;
}

int FOC_ILOOP_VoltageLimitReached(void)
{
    return s_near_limit_count >= U_VECTOR_STOP_CYCLES;
}

void FOC_ILOOP_ISR(void)
{
    abc_t       iabc;
    alphabeta_t iab, uab;
    qd_t        iqd, uqd;
    float       ed, eq, lim, u_mag;
    const float dt = 0.00005f;      /* 1/20kHz */

    if (!g_iloop.enable) { return; }

    /* 编码器由主循环低速读取；每个 PWM/ADC 中断按电角速度外推角度，
     * 补偿主循环 I2C 与 VOFA 串口发送造成的角度滞后。 */
    g_iloop.theta_e = FOC_NormalizeAngle(g_iloop.theta_e + g_iloop.omega_e * dt);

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

    /* d/q 合成电压限幅到圆形边界，并监视是否持续逼近限幅。 */
    u_mag = sqrtf(uqd.d * uqd.d + uqd.q * uqd.q);
    if (u_mag >= U_VECTOR_STOP_RATIO * g_iloop.u_max) {
        if (s_near_limit_count < U_VECTOR_STOP_CYCLES) { s_near_limit_count++; }
    } else {
        s_near_limit_count = 0U;
    }
    if (u_mag > g_iloop.u_max && u_mag > 0.0f) {
        float scale = g_iloop.u_max / u_mag;
        uqd.d *= scale;
        uqd.q *= scale;
    }

    g_iloop.ud_out = uqd.d;
    g_iloop.uq_out = uqd.q;

    /* 统计控制周期内的量，供 10ms VOFA 遥测使用。 */
    s_telem_sum[0] += g_iloop.id;
    s_telem_sum[1] += g_iloop.iq;
    s_telem_sum[2] += g_iloop.ud_out;
    s_telem_sum[3] += g_iloop.uq_out;
    s_telem_count++;

    uab = FOC_Rev_Park(uqd, g_iloop.theta_e);
    FOC_PWM_SetVoltage(uab, g_iloop.vbus);
}
