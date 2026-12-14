#ifndef __FOC_CURRENT_H
#define __FOC_CURRENT_H

#include "main.h"
#include "adc.h"

/* 第一步：只读三相原始值，不做任何换算/控制 */
void  FOC_CURRENT_Init(void);
float FOC_CURRENT_GetRaw(int idx);   /* 0=A 1=B 2=C，原始 ADC 计数 */

#endif
