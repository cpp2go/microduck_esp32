// SPDX-License-Identifier: MIT
//
// TODO: SPI1 ICM-42688 实驱（WHO_AM_I / 加速度·陀螺量程 / 数据就绪）。
// 当前返回 invalid，上行帧仍填满字段（零值）。

#include "imu_icm42688.h"

#include <string.h>

bool imu_icm42688_init(void)
{
    /* TODO: HAL_SPI + CS PA4，软复位，配置 ODR≈1kHz，FS accel ±4g / gyro ±500dps */
    return true;
}

bool imu_icm42688_read(imu_sample_t *out)
{
    if (!out) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->valid = false;
    return false;
}
