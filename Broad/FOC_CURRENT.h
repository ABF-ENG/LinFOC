#ifndef __FOC_CURRENT_H
#define __FOC_CURRENT_H

#include "main.h"
#include "adc.h"
#include "foc_math.h"

void  FOC_CURRENT_Init(void);   /* 启动采样 + 零点标定（上电时电机必须静止） */
abc_t FOC_CURRENT_Get(void);    /* 换算成安培 */
float FOC_CURRENT_GetRaw(int idx);   /* 0=A 1=B 2=C，原始 ADC 计数 */

#endif
