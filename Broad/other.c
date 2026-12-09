#include "other.h"

uint8_t Button_Pressed(void)
{
    static uint8_t last = 1;          /* 1 = 松开 */
    uint8_t now = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0);

    if (last == 1 && now == 0) {     
        HAL_Delay(10);                
        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_0) == 0) {
            last = 0;
            return 1;
        }
    }
    if (now == 1) {         
        last = 1;
    }
    return 0;
}

//有感位置环实现舵机效果
//	if (Button_Pressed()) {
//		loop.target_rad += 30.0f * FOC_Pai / 180.0f;  

//		if (loop.target_rad >= FOC_2Pai) {             /* 满了绕回 0° */
//			loop.target_rad -= FOC_2Pai;
//		}
//	}

//	FOC_LOOP_Step(&loop, 12.0f);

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