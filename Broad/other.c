#include "other.h"

uint8_t Button_conctrl()
{
	if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0) == GPIO_PIN_RESET)
	{
		HAL_Delay(20);
		if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0) == GPIO_PIN_RESET)
		{
			return 1;
		}
		else
		{
			return 0;
		}
	}
}

/* VOFA+ JustFloat：3 个 float(小端) + 帧尾 00 00 80 7F */
void VOFA_Send3(float a, float b, float c)
{
    uint8_t buf[16];
    float   v[3];

    v[0] = a;  v[1] = b;  v[2] = c;
    memcpy(&buf[0], &v[0], 4);
    memcpy(&buf[4], &v[1], 4);
    memcpy(&buf[8], &v[2], 4);
    buf[12] = 0x00;
    buf[13] = 0x00;
    buf[14] = 0x80;
    buf[15] = 0x7F;

    HAL_UART_Transmit(&huart2, buf, 16, 100);
}