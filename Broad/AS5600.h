#ifndef __AS5600_H
#define __AS5600_H

#include "main.h"
#include "i2c.h"

/* 7 位地址 0x36，HAL 要求左移一位 */
#define AS5600_ADDR   (0x36 << 1)

/* 读原始角度寄存器 0x0E/0x0F：12 位，0~4095 对应 0~360 度
 * 返回 0 = 成功，1 = I2C 失败 */
uint8_t AS5600_ReadRaw(uint16_t *raw);

/* 读状态寄存器 0x0B：bit5=MD 检测到磁铁, bit4=ML 太弱, bit3=MH 太强
 * 正常值应为 0x20 */
uint8_t AS5600_ReadStatus(uint8_t *st);

#endif
