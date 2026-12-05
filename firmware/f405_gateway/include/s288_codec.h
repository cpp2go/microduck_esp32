// SPDX-License-Identifier: MIT
// Unitree J288/S288 包编解码（对齐 digital_servo + 本仓 ut_s288_codec）
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "board.h"

#ifdef __cplusplus
extern "C" {
#endif

#define S288_CMD_LEN F405_S288_CMD_LEN
#define S288_FBK_LEN F405_S288_FBK_LEN
#define S288_RATIO (70070.0f / 243.0f)

#define S288_MODE_LOCK 0
#define S288_MODE_FOC 1

typedef struct {
    uint8_t id;
    uint8_t mode;
    bool timeout;
    float output_pos;
    float output_spd;
    float output_tor;
    int8_t temp_c;
} s288_feedback_t;

uint32_t s288_crc32(const uint8_t *data, size_t len);

void s288_build_control(uint8_t id, uint8_t mode, bool timeout, float output_tor, float output_spd,
                        float output_pos, float kp, float kd, uint8_t out20[S288_CMD_LEN]);

bool s288_parse_feedback(const uint8_t in26[S288_FBK_LEN], s288_feedback_t *out);

#ifdef __cplusplus
}
#endif
