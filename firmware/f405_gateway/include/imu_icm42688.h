// SPDX-License-Identifier: MIT
// ICM-42688 SPI1 驱动桩 — 帧字段保留；实机 TODO。
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float gx_rad_s;
    float gy_rad_s;
    float gz_rad_s;
    bool valid;
} imu_sample_t;

bool imu_icm42688_init(void);
bool imu_icm42688_read(imu_sample_t *out);

#ifdef __cplusplus
}
#endif
