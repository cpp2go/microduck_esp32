// SPDX-License-Identifier: MIT
// USART1 PA9 单线半双工 6 Mbps：发 20 B → 丢回显 → 收 26 B
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "s288_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

bool s288_bus_init(void);

/// 对单个 ID 发 FOC/LOCK 指令并解析反馈。broadcast(id=15) 不收反馈。
bool s288_bus_cmd_fbk(uint8_t id, uint8_t mode, float goal_rad, float kp, float kd,
                      s288_feedback_t *fbk);

/// 安全停：mode=LOCK，kp/kd/tor=0，保留最近目标位置。
bool s288_bus_safe_stop_all(const float last_pos[F405_NUM_JOINTS]);

#ifdef __cplusplus
}
#endif
