#ifndef FOC_SPWM_H
#define FOC_SPWM_H

#include "stm32f4xx_hal.h"
#include "main.h"
#include "tim.h"
#include "FOC_math.h"
#include "FOC_PWM.h"

#define FOC_POLE_PAIRS   7      /* 2208-80T：7 对极 */

typedef struct {
    float theta_e;      /* 电角度 (rad)          */
    float freq;         /* 当前电频率 (Hz)       */
    float freq_target;  /* 目标电频率 (Hz)       */
    float freq_step;    /* 每次调用最大变化 (Hz)  */
    float uq;           /* 电压幅值 (V)          */
    float vbus;         /* 母线电压 (V)          */
} FOC_SPWM_t;

void FOC_SPWM_Init(FOC_SPWM_t *s);
void FOC_SPWM_SetTarget(FOC_SPWM_t *s, float rpm);
void FOC_SPWM_SetVoltage(FOC_SPWM_t *s, float uq_volts);
void FOC_SPWM_Step(FOC_SPWM_t *s, float dt);

#endif