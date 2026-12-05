// SPDX-License-Identifier: MIT
//
// STM32F405 Cube/HAL 板级实现（USART1 半双工 6 Mbps + USART2 对 P4）。
// 需在 CubeMX 生成工程后：
//   - 定义 F405_USE_STM32_HAL
//   - 提供 huart1 / huart2（见 CubeMX/README.md）
//   - 将本文件编入工程，排除 board_hal_host.c

#include "board_hal.h"

#include "board.h"

#ifndef F405_USE_STM32_HAL
/* 未接 HAL 时提供弱符号桩，避免纯骨架链接失败；真机务必定义 F405_USE_STM32_HAL。 */
#include <stdint.h>

__attribute__((weak)) bool board_hal_init(void)
{
    return false;
}
__attribute__((weak)) uint32_t board_millis(void)
{
    return 0;
}
__attribute__((weak)) void board_delay_ms(uint32_t ms)
{
    (void)ms;
}
__attribute__((weak)) bool p4_uart_write(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return false;
}
__attribute__((weak)) int p4_uart_read(uint8_t *data, size_t max_len)
{
    (void)data;
    (void)max_len;
    return 0;
}
__attribute__((weak)) bool s288_uart_tx(const uint8_t *data, size_t len)
{
    (void)data;
    (void)len;
    return false;
}
__attribute__((weak)) int s288_uart_rx(uint8_t *data, size_t need, uint32_t timeout_ms)
{
    (void)data;
    (void)need;
    (void)timeout_ms;
    return 0;
}
__attribute__((weak)) void s288_uart_flush_rx(void) {}

#else /* F405_USE_STM32_HAL */

#include "main.h"
#include "usart.h"

extern UART_HandleTypeDef huart1; /* S288 half-duplex */
extern UART_HandleTypeDef huart2; /* P4 */

bool board_hal_init(void)
{
    /* Cube 已 MX_USART1/2_Init；此处仅清 RX */
    s288_uart_flush_rx();
    __HAL_UART_FLUSH_DRREGISTER(&huart2);
    return true;
}

uint32_t board_millis(void)
{
    return HAL_GetTick();
}

void board_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

bool p4_uart_write(const uint8_t *data, size_t len)
{
    return HAL_UART_Transmit(&huart2, (uint8_t *)data, (uint16_t)len, 20) == HAL_OK;
}

int p4_uart_read(uint8_t *data, size_t max_len)
{
    if (!data || max_len == 0) {
        return 0;
    }
    size_t got = 0;
    while (got < max_len) {
        uint8_t b;
        if (HAL_UART_Receive(&huart2, &b, 1, 0) != HAL_OK) {
            break;
        }
        data[got++] = b;
    }
    return (int)got;
}

bool s288_uart_tx(const uint8_t *data, size_t len)
{
    /* 与宇树例程一致：HAL_HalfDuplex_Init 后 Transmit */
    return HAL_UART_Transmit(&huart1, (uint8_t *)data, (uint16_t)len, 2) == HAL_OK;
}

int s288_uart_rx(uint8_t *data, size_t need, uint32_t timeout_ms)
{
    if (!data || need == 0) {
        return 0;
    }
    if (HAL_UART_Receive(&huart1, data, (uint16_t)need, timeout_ms) == HAL_OK) {
        return (int)need;
    }
    /* 部分超时：返回已收字节不可靠，简化为 0；上层超时重试。 */
    return 0;
}

void s288_uart_flush_rx(void)
{
    __HAL_UART_FLUSH_DRREGISTER(&huart1);
    while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE)) {
        (void)huart1.Instance->DR;
    }
}

#endif /* F405_USE_STM32_HAL */
