#ifndef __FOC_LOOP_H
#define __FOC_LOOP_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"
#include "AS5600.h"

#define FOC_POLE_PAIRS   7
#define FOC_ENC_CPR      4096.0f

typedef struct {
    float mech_rad;      /* 实测机械角 rad */
    float elec_rad;      /* 实测电角度 rad */
    float target_rad;    /* 目标机械角 rad */
    float kp;            /* 比例系数 V/rad */
    float uq_max;        /* 电压上限 V */
    float dir;           /* 方向：+1 或 -1 */
} FOC_LOOP_t;

void  FOC_LOOP_Init(FOC_LOOP_t *s);
void  FOC_LOOP_Step(FOC_LOOP_t *s, float vbus);
void  FOC_LOOP_SetTargetDeg(FOC_LOOP_t *s, float deg);
float FOC_LOOP_GetDeg(FOC_LOOP_t *s);

#endif