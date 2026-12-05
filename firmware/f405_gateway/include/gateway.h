// SPDX-License-Identifier: MIT
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool gateway_init(void);

/// 跑一次 50 Hz 拍：收 P4 下行 → 更新 S288 → 组上行状态。
void gateway_tick(void);

#ifdef __cplusplus
}
#endif
