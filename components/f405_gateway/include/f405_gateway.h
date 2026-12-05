// SPDX-License-Identifier: MIT
//
// P4-side UART gateway to STM32F405 (IMU + VL53 + S288). Skeleton: pack/send
// joint targets, parse status, fill obs/servo mirrors, timeout safety hook.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "f405_proto.h"
#include "microduck_model.h"
#include "servo_bus.h"

#ifdef __cplusplus
extern "C" {
#endif

/// Called when uplink is stale longer than the configured timeout (default 40 ms).
typedef void (*f405_timeout_hook_t)(void *user);

bool f405_gateway_init(void);
bool f405_gateway_ready(void);
void f405_gateway_deinit(void);

void f405_gateway_set_timeout_hook(f405_timeout_hook_t hook, void *user);

/// Drain UART RX into the frame parser; update latest status / timeout flag.
void f405_gateway_poll_rx(void);

/// True if no valid 0x81 frame within the timeout window (or never received).
bool f405_gateway_uplink_stale(void);

/// Latest unpacked status (zeros if none). Thread-safe vs poll/send on control task.
void f405_gateway_get_status(f405_status_t *out);
bool f405_gateway_has_status(void);

/// Copy gyro (rad/s) and approximate projected gravity from last status accel.
/// Gravity ≈ −normalize(accel); upright ICM +Z → [0,0,-1] when stationary.
bool f405_gateway_copy_imu(float gyro_out[3], float gravity_out[3]);

/// Mirror joint feedback into a servo_state_t (pos/vel/pos_rel; keeps last_policy_action).
bool f405_gateway_fill_servo_state(servo_state_t *out);

/// Fill obs[6:48] from gateway joint feedback + last sent policy action.
void f405_gateway_write_obs_proprio(float *obs61);

/// Build absolute joint goals from 14-D policy action (HOME + scale×scatter) and send 0x01.
bool f405_gateway_send_goals_rel(const float policy_action[MICRODUCK_POLICY_ACTION_LEN]);

/// Send an already-filled 15-joint command block.
bool f405_gateway_send_joint_cmds(const f405_joint_cmd_t cmds[F405_NUM_JOINTS]);

/// Request safe stop on the wire: zero torque / kp/kd, hold last or home positions.
bool f405_gateway_send_safe_stop(void);

uint32_t f405_gateway_tx_count(void);
uint32_t f405_gateway_rx_ok(void);
uint32_t f405_gateway_rx_crc_fail(void);
uint32_t f405_gateway_timeout_count(void);

#ifdef __cplusplus
}
#endif
