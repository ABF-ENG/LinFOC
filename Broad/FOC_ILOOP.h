#ifndef __FOC_ILOOP_H
#define __FOC_ILOOP_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"

typedef struct {
    volatile float theta_e; /* ISR 推进的电角度，主循环用编码器校正 */
    volatile float omega_e; /* 编码器估算的电角速度 (rad/s) */
    float id_ref;
    float iq_ref;
    float id;           /* 反馈（Park 变换后的 d 轴电流） */
    float iq;           /* 反馈（Park 变换后的 q 轴电流） */
    float kp;           /* V/A */
    float ki;           /* V/(A·s) */
    float u_max;        /* 输出电压限幅 */
    float integ_d;
    float integ_q;
    float ud_out;
    float uq_out;
    float vbus;
    uint8_t enable;
} FOC_ILOOP_t;

typedef struct {
    float id, iq, ud, uq;
    uint32_t samples;
} FOC_ILOOP_Telemetry_t;

extern FOC_ILOOP_t g_iloop;

void FOC_ILOOP_Init(void);
void FOC_ILOOP_SetAngle(float theta_e);
void FOC_ILOOP_Start(float id_ref, float iq_ref);
void FOC_ILOOP_Stop(void);
void FOC_ILOOP_ISR(void);          /* 在 ADC 注入转换完成中断里调用，20kHz */
int  FOC_ILOOP_ReadTelemetry(FOC_ILOOP_Telemetry_t *out); /* 取走并清空遥测均值 */
int  FOC_ILOOP_VoltageLimitReached(void); /* 持续接近电压限幅时返回 1 */

#endif
