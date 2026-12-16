#ifndef __FOC_ILOOP_H
#define __FOC_ILOOP_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"

typedef struct {
    float theta_e;      /* 电角度，由主循环 1ms 更新一次 */
    float omega_e;      /* 电角速度 rad/s，由主循环更新，用于中断内角度外推 */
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

extern FOC_ILOOP_t g_iloop;

void FOC_ILOOP_Init(void);
void FOC_ILOOP_SetAngle(float theta_e);
void FOC_ILOOP_SetSpeed(float omega_e);
void FOC_ILOOP_Start(float id_ref, float iq_ref);
void FOC_ILOOP_SetRef(float id_ref, float iq_ref);
void FOC_ILOOP_Stop(void);
void FOC_ILOOP_ISR(void);          /* 在 ADC 注入转换完成中断里调用，20kHz */

#endif
