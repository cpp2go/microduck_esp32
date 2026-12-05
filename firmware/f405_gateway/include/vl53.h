// SPDX-License-Identifier: MIT
// VL53 I2C1 驱动桩 — range_mm 字段保留；实机 TODO。
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool vl53_init(void);

/// 成功时写入毫米距离；失败返回 false（调用方填 0xFFFF）。
bool vl53_read_mm(uint16_t *range_mm);

#ifdef __cplusplus
}
#endif
