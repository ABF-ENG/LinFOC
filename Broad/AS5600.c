#include "AS5600.h"

uint8_t AS5600_ReadRaw(uint16_t *raw)
{
    uint8_t buf[2];

    if (HAL_I2C_Mem_Read(&hi2c1, AS5600_ADDR, 0x0E,
                         I2C_MEMADD_SIZE_8BIT, buf, 2, 50) != HAL_OK) {
        return 1;
    }

    /* 0x0E：角度高 4 位在低半字节；0x0F：低 8 位 */
    *raw = (uint16_t)(((buf[0] & 0x0F) << 8) | buf[1]);
    return 0;
}

uint8_t AS5600_ReadStatus(uint8_t *st)
{
    if (HAL_I2C_Mem_Read(&hi2c1, AS5600_ADDR, 0x0B,
                         I2C_MEMADD_SIZE_8BIT, st, 1, 50) != HAL_OK) {
        return 1;
    }
    return 0;
}

