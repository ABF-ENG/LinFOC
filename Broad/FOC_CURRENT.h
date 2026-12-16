#ifndef __FOC_CURRENT_H
#define __FOC_CURRENT_H

#include "main.h"
#include "adc.h"
#include "foc_math.h"

typedef struct {
    abc_t mean;                /* 窗口内所有转换的平均电流，未做共模校正 */
    abc_t ripple;              /* 各相窗口内最大值 - 最小值，单位 A */
    abc_t raw_mean;            /* 三相 ADC 原始窗口均值，单位 count */
    abc_t zero;                 /* 开机标定保存的 ADC 零点，单位 count */
    uint32_t samples;          /* 实际完成的三相转换序列数 */
} FOC_CURRENT_Window_t;

int   FOC_CURRENT_Init(void);  /* 启动 ADC 并标定，1=成功，0=失败 */
int   FOC_CURRENT_CalibrateZero(void); /* ADC 已运行、零矢量稳定时重新标定 */
abc_t FOC_CURRENT_Get(void);    /* 换算成安培 */
float FOC_CURRENT_GetRaw(int idx);   /* 0=A 1=B 2=C，原始 ADC 计数 */
int   FOC_CURRENT_ReadWindow(FOC_CURRENT_Window_t *out); /* 取出并清空统计窗口 */
abc_t FOC_CURRENT_GetInstant(void); /* 供 20kHz 电流环使用的滤波后瞬时电流（A） */

#endif
