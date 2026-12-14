#ifndef __FOC_SPEED_H
#define __FOC_SPEED_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"
#include "AS5600.h"

#define FOC_POLE_PAIRS   7
#define FOC_ENC_CPR      4096.0f
#define SPEED_WIN        6        /* 测速窗口：6 个 1ms 周期 */

typedef struct {
    float    mech_rad;      /* 当前机械角 */
    float    last_rad;      /* 上一拍角度 */
    float    acc_rad;       /* 窗口内累计转过的角度 */
    uint16_t cnt;           /* 窗口计数 */

    float speed;            /* 实测角速度 rad/s */
    float target_rad_s;     /* 目标角速度 rad/s */

    float kp, ki;           /* 电流模式用：A/(rad/s)、A/(rad/s·s) */
    float integ;
    float iq_max;           /* q 轴电流上限 (A) */
    float iq_cmd;           /* 电流模式输出 */

    float uq_out;           /* 电压模式输出 (V) */
    float dir;
} FOC_SPEED_t;

void  FOC_SPEED_Init(FOC_SPEED_t *s);
void  FOC_SPEED_SetTargetRpm(FOC_SPEED_t *s, float rpm);
float FOC_SPEED_GetRpm(FOC_SPEED_t *s);

/* 电流模式：只算 iq_cmd，交给电流环执行 */
void  FOC_SPEED_Step(FOC_SPEED_t *s, float dt);

/* 电压模式：直接算 uq 并驱动 PWM（以前那套，用来对比） */
void  FOC_SPEED_StepVoltage(FOC_SPEED_t *s, float dt, float vbus);

#endif
