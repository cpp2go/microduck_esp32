// SPDX-License-Identifier: MIT
// Host 仿真 HAL：无真实 UART/SPI；供编解码与控制环联编。

#include "board_hal.h"

#include <string.h>
#include <time.h>

#ifndef F405_HOST_SIM
#error "board_hal_host.c requires -DF405_HOST_SIM"
#endif

static uint32_t s_ms;

bool board_hal_init(void)
{
    s_ms = 0;
    return true;
}

uint32_t board_millis(void)
{
    return s_ms;
}

void board_delay_ms(uint32_t ms)
{
    s_ms += ms;
}

bool p4_uart_write(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return true;
}

int p4_uart_read(uint8_t *data, size_t max_len)
{
    (void)data;
    (void)max_len;
    return 0;
}

bool s288_uart_tx(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return true;
}

int s288_uart_rx(uint8_t *data, size_t need, uint32_t timeout_ms)
{
    (void)data;
    (void)need;
    /* 推进虚拟时钟，避免上层按 millis 超时的忙等死循环 */
    if (timeout_ms == 0) {
        s_ms += 1;
    } else {
        s_ms += timeout_ms;
    }
    return 0;
}

void s288_uart_flush_rx(void) {}
