#ifndef __FOC_SPEED_H
#define __FOC_SPEED_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"
#include "AS5600.h"

#define FOC_POLE_PAIRS   7
#define FOC_ENC_CPR      4096.0f
#define THETA_OFFSET     3.531f   /* 新 2808 电机四方向静态电压标定（rad） */
#define SPEED_WIN        10       /* 测速窗口：5 个 1ms 周期 */

typedef struct {
    float    mech_rad;      /* 当前机械角 */
    float    last_rad;      /* 上一拍角度 */
    float    acc_rad;       /* 窗口内累计转过的角度 */
    uint16_t cnt;           /* 窗口计数 */

    float speed;            /* 实测角速度 rad/s */
    float target_rad_s;     /* 目标角速度 rad/s */

    float kp, ki;
    float integ;
    float uq_max;
    float dir;
	float uq_out;
} FOC_SPEED_t;

void  FOC_SPEED_Init(FOC_SPEED_t *s);
void  FOC_SPEED_SetTargetRpm(FOC_SPEED_t *s, float rpm);
void  FOC_SPEED_Step(FOC_SPEED_t *s, float dt, float vbus);
float FOC_SPEED_GetRpm(FOC_SPEED_t *s);

#endif