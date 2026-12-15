#ifndef OTHER_H
#define OTHER_H

#include "main.h"
#include "FOC_PWM.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

void VOFA_Send3(float a, float b, float c);
void VOFA_Send6(float a, float b, float c, float d, float e, float f);
void VOFA_Send12(float a, float b, float c, float d, float e, float f,
                 float g, float h, float i, float j, float k, float l);
uint8_t Button_Pressed(void);

#endif
