// SPDX-License-Identifier: MIT
// 板级 HAL 抽象：真机接 Cube HAL；HOST_SIM 用桩便于编解码联调。
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool board_hal_init(void);

uint32_t board_millis(void);
void board_delay_ms(uint32_t ms);

/* 对 P4：USART2 */
bool p4_uart_write(const uint8_t *data, size_t len);
int p4_uart_read(uint8_t *data, size_t max_len); /* 非阻塞，返回读到的字节数 */

/* 对 S288：USART1 半双工 */
bool s288_uart_tx(const uint8_t *data, size_t len);
int s288_uart_rx(uint8_t *data, size_t need, uint32_t timeout_ms);
void s288_uart_flush_rx(void);

#ifdef __cplusplus
}
#endif
