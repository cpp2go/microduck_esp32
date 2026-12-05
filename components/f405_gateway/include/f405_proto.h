// SPDX-License-Identifier: MIT
//
// ESP32-P4 ↔ STM32F405 UART frame codec (no ESP-IDF deps — host-testable).
// Wire format: docs/f405-gateway.md / Project protocol note (AA 55 + CRC16-CCITT).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "microduck_model.h"

#ifdef __cplusplus
extern "C" {
#endif

#define F405_MAGIC0 0xAAu
#define F405_MAGIC1 0x55u

#define F405_CMD_JOINT_TARGET 0x01u
#define F405_CMD_STATUS 0x81u

#define F405_JOINT_BYTES 8
#define F405_NUM_JOINTS MICRODUCK_NUM_JOINTS

#define F405_DOWN_PAYLOAD_LEN (F405_NUM_JOINTS * F405_JOINT_BYTES) /* 120 */
#define F405_DOWN_LEN_FIELD (2u + F405_DOWN_PAYLOAD_LEN)           /* seq+cmd+payload */
#define F405_DOWN_FRAME_LEN (4u + F405_DOWN_LEN_FIELD + 2u)        /* magic+len+body+crc */

#define F405_UP_PAYLOAD_LEN (4u + 12u + 2u + F405_NUM_JOINTS * F405_JOINT_BYTES) /* 138 */
#define F405_UP_LEN_FIELD (2u + F405_UP_PAYLOAD_LEN)
#define F405_UP_FRAME_LEN (4u + F405_UP_LEN_FIELD + 2u)

#define F405_RANGE_INVALID 0xFFFFu

/// CRC16-CCITT: init 0xFFFF, poly 0x1021, MSB-first; covers from `len` through payload.
uint16_t f405_crc16_ccitt(const uint8_t *data, size_t len);

typedef struct {
    float pos_rad;
    float kp;
    float kd;
    float tor_nm;
} f405_joint_cmd_t;

typedef struct {
    float pos_rad;
    float vel_rad_s;
    float tor_nm;
    int8_t temp_c;
    uint8_t flags; /* bit0 timeout, bit1 comm err */
} f405_joint_fbk_t;

typedef struct {
    uint32_t ts_ms;
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float gx_rad_s;
    float gy_rad_s;
    float gz_rad_s;
    uint16_t range_mm;
    f405_joint_fbk_t joints[F405_NUM_JOINTS];
} f405_status_t;

/// Pack downlink cmd 0x01. Returns bytes written (= F405_DOWN_FRAME_LEN) or 0 on error.
size_t f405_pack_joint_target(uint8_t seq, const f405_joint_cmd_t cmds[F405_NUM_JOINTS],
                              uint8_t out[F405_DOWN_FRAME_LEN]);

/// Feed one byte into the RX parser. Returns true when a full valid frame is ready.
bool f405_rx_feed(uint8_t byte, uint8_t *cmd_out, const uint8_t **payload_out, size_t *payload_len_out,
                  uint8_t *seq_out);

/// Reset RX hunt state (call after consuming a frame or on link reset).
void f405_rx_reset(void);

/// Unpack uplink cmd 0x81 payload into engineering units. Payload length must be F405_UP_PAYLOAD_LEN.
bool f405_unpack_status(const uint8_t *payload, size_t payload_len, f405_status_t *out);

/// Convenience: pack + (optional) verify by unpacking status payload helpers for tests.
bool f405_pack_status_for_test(uint8_t seq, const f405_status_t *st, uint8_t out[F405_UP_FRAME_LEN]);

#ifdef __cplusplus
}
#endif
