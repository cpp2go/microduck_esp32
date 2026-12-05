// SPDX-License-Identifier: MIT
// STM32F405 网关板级引脚与常量（对齐 Project 协议 docs/f405-gateway-protocol.md）
#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define F405_NUM_JOINTS 15

/* 控制环 */
#define F405_LOOP_HZ 50
#define F405_LOOP_PERIOD_MS 20
#define F405_DOWNLINK_TIMEOUT_MS 40

/* 对 P4：USART2 PA2/PA3 */
#define F405_P4_UART_BAUD_DEFAULT 115200u
#define F405_P4_UART_BAUD_TARGET 921600u

/* 对 S288：USART1 PA9 单线半双工 6 Mbps */
#define F405_S288_UART_BAUD 6000000u
#define F405_S288_CMD_LEN 20
#define F405_S288_FBK_LEN 26

/* 关节 slot → S288 id（与 microduck MICRODUCK_S288_JOINT_IDS 一致） */
static const uint8_t F405_S288_IDS[F405_NUM_JOINTS] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14,
};

/* 零位（rad），对齐 MICRODUCK_DEFAULT_POSITION */
static const float F405_DEFAULT_POSITION[F405_NUM_JOINTS] = {
    0.0f, -0.0873f, -0.4579f, -0.0049f, 0.4530f, 0.3491f, 0.3491f, 0.0f, 0.0f, 0.0f,
    0.0f, 0.0873f, 0.4579f, 0.0049f, -0.4530f,
};

/*
 * 引脚摘要（CubeMX / HAL 配置时使用）：
 *   USART1 TX  PA9   — S288 半双工（经 74LVC125）
 *   USART2 TX  PA2   — 对 P4
 *   USART2 RX  PA3   — 对 P4
 *   SPI1 SCK   PA5   — ICM-42688
 *   SPI1 MISO  PA6
 *   SPI1 MOSI  PA7
 *   SPI1 CS    PA4
 *   I2C1 SCL   PB6   — VL53
 *   I2C1 SDA   PB7
 *   VL53 XSHUT — 任意 GPIO（板级决定，见 board_hal）
 */

#ifdef __cplusplus
}
#endif
