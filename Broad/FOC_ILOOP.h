#ifndef __FOC_ILOOP_H
#define __FOC_ILOOP_H

#include "main.h"
#include "foc_math.h"
#include "FOC_PWM.h"
#include "FOC_CURRENT.h"
#include "AS5600.h"

#define FOC_POLE_PAIRS   7   //电机极对数
#define FOC_ENC_CPR      4096.0f

typedef struct {
    float theta_e;      /* 电角度 */
    float id_ref;       /* d 轴电流目标 (A) */
    float iq_ref;       /* q 轴电流目标 (A) */
    float id;           /* 实测 d 轴电流 */
    float iq;           /* 实测 q 轴电流 */

    float kp;
    float ki;
    float integ_d;
    float integ_q;
    float u_max;     
    float vbus;
    float dir;
	
	float ud_out;       /* 实际输出的 d 轴电压，调试用 */
    float uq_out;       /* 实际输出的 q 轴电压，调试用 */

    float theta_offset; /* 电角度零点偏移（上电自动标定） */
} FOC_ILOOP_t;

void FOC_ILOOP_Init(FOC_ILOOP_t *s);

/* 电角度对齐：上电时让定子磁场固定，把转子吸到已知位置，
 * 再读出编码器算偏移。必须在电机能自由转动时调用。 */
void FOC_ILOOP_Align(FOC_ILOOP_t *s);

void FOC_ILOOP_Step(FOC_ILOOP_t *s, float dt);

#endif