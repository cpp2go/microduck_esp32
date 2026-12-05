// SPDX-License-Identifier: MIT
//
// TODO: I2C1 VL53 测距（XSHUT 拉高、地址、单次测距）。
// 失败时调用方写 range_mm = 0xFFFF。

#include "vl53.h"

bool vl53_init(void)
{
    /* TODO: HAL_I2C PB6/PB7 + XSHUT GPIO */
    return true;
}

bool vl53_read_mm(uint16_t *range_mm)
{
    if (!range_mm) {
        return false;
    }
    (void)range_mm;
    return false;
}
