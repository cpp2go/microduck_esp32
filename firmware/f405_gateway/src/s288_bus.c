// SPDX-License-Identifier: MIT
//
// S288 半双工收发：发 20 字节后丢弃回显，再收 26 字节反馈。
// 参考 unitreerobotics/digital_servo STM32 HAL_HalfDuplex + 本仓协议说明。

#include "s288_bus.h"

#include <string.h>

#include "board_hal.h"

bool s288_bus_init(void)
{
    s288_uart_flush_rx();
    return true;
}

static bool rx_exact(uint8_t *buf, int need, uint32_t timeout_ms)
{
    int got = 0;
    const uint32_t t0 = board_millis();
    int spins = 0;
    while (got < need) {
        if ((board_millis() - t0) > timeout_ms) {
            return false;
        }
        /* 防御：仿真/异常下 millis 不前进时避免死循环 */
        if (++spins > (int)timeout_ms * 1000 + need * 8 + 64) {
            return false;
        }
        const int n = s288_uart_rx(buf + got, (size_t)(need - got), 1);
        if (n > 0) {
            got += n;
        }
    }
    return true;
}

static void discard_echo(const uint8_t *tx, size_t tx_len)
{
    /* 半双工经缓冲时可能回读到自身发送；丢弃最多 tx_len 字节（匹配则停）。 */
    uint8_t echo[S288_CMD_LEN];
    size_t matched = 0;
    const uint32_t t0 = board_millis();
    while (matched < tx_len && (board_millis() - t0) < 2u) {
        uint8_t b = 0;
        if (s288_uart_rx(&b, 1, 1) != 1) {
            break;
        }
        if (b == tx[matched]) {
            echo[matched++] = b;
        } else if (matched == 0) {
            /* 非回显起始 — 可能已是反馈头，塞回不可用；交给后续 RX 重同步。 */
            break;
        } else {
            break;
        }
    }
    (void)echo;
}

bool s288_bus_cmd_fbk(uint8_t id, uint8_t mode, float goal_rad, float kp, float kd,
                      s288_feedback_t *fbk)
{
    uint8_t cmd[S288_CMD_LEN];
    s288_build_control(id, mode, true, 0.0f, 0.0f, goal_rad, kp, kd, cmd);

    s288_uart_flush_rx();
    if (!s288_uart_tx(cmd, sizeof(cmd))) {
        return false;
    }
    discard_echo(cmd, sizeof(cmd));

    if (id == 15) {
        return true; /* broadcast */
    }

    uint8_t raw[S288_FBK_LEN];
    if (!rx_exact(raw, S288_FBK_LEN, 5)) {
        return false;
    }

    if (raw[0] != 0xFC || raw[1] != 0xEE) {
        int shift = -1;
        for (int i = 0; i < S288_FBK_LEN - 1; ++i) {
            if (raw[i] == 0xFC && raw[i + 1] == 0xEE) {
                shift = i;
                break;
            }
        }
        if (shift <= 0) {
            return false;
        }
        memmove(raw, raw + shift, (size_t)(S288_FBK_LEN - shift));
        if (!rx_exact(raw + (S288_FBK_LEN - shift), shift, 3)) {
            return false;
        }
    }

    s288_feedback_t parsed;
    if (!s288_parse_feedback(raw, &parsed)) {
        return false;
    }
    if (parsed.id != id) {
        return false;
    }
    if (fbk) {
        *fbk = parsed;
    }
    return true;
}

bool s288_bus_safe_stop_all(const float last_pos[F405_NUM_JOINTS])
{
    if (!last_pos) {
        return false;
    }
    bool ok = true;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        const uint8_t id = F405_S288_IDS[i];
        s288_feedback_t fbk;
        if (!s288_bus_cmd_fbk(id, S288_MODE_LOCK, last_pos[i], 0.0f, 0.0f, &fbk)) {
            ok = false;
        }
    }
    return ok;
}
