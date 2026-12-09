#ifndef OTHER_H
#define OTHER_H

#include "main.h"
#include "FOC_PWM.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

void VOFA_Send3(float a, float b, float c);
uint8_t Button_Pressed(void);

#endif