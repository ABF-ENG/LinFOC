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

/* 诊断帧：ia, ib, ic, 三相和, 阶段编号, 三相中最大的峰峰值。 */
void VOFA_Send6(float a, float b, float c, float d, float e, float f)
{
    uint8_t buf[28];
    float values[6];
    values[0] = a; values[1] = b; values[2] = c;
    values[3] = d; values[4] = e; values[5] = f;
    memcpy(buf, values, sizeof(values));
    buf[24] = 0x00; buf[25] = 0x00; buf[26] = 0x80; buf[27] = 0x7F;
    HAL_UART_Transmit(&huart2, buf, sizeof(buf), 100);
}

/* 诊断帧：原 6 通道 + raw ADC 窗口均值 A/B/C + 标定零点 A/B/C。 */
void VOFA_Send12(float a, float b, float c, float d, float e, float f,
                 float g, float h, float i, float j, float k, float l)
{
    uint8_t buf[52];
    float values[12] = {a, b, c, d, e, f, g, h, i, j, k, l};
    memcpy(buf, values, sizeof(values));
    buf[48] = 0x00; buf[49] = 0x00; buf[50] = 0x80; buf[51] = 0x7F;
    HAL_UART_Transmit(&huart2, buf, sizeof(buf), 100);
}
