// SPDX-License-Identifier: MIT

#include "gateway.h"

#include <string.h>

#include "board.h"
#include "board_hal.h"
#include "f405_proto.h"
#include "imu_icm42688.h"
#include "s288_bus.h"
#include "vl53.h"

static f405_joint_cmd_t s_cmds[F405_NUM_JOINTS];
static float s_last_pos[F405_NUM_JOINTS];
static f405_joint_fbk_t s_fbk[F405_NUM_JOINTS];
static uint32_t s_last_down_ms;
static uint8_t s_up_seq;
static bool s_safe_latched;

bool gateway_init(void)
{
    memset(s_fbk, 0, sizeof(s_fbk));
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        s_last_pos[i] = F405_DEFAULT_POSITION[i];
        s_cmds[i].pos_rad = F405_DEFAULT_POSITION[i];
        s_cmds[i].kp = 0.0f;
        s_cmds[i].kd = 0.0f;
        s_cmds[i].tor_nm = 0.0f;
        s_fbk[i].pos_rad = F405_DEFAULT_POSITION[i];
    }
    s_last_down_ms = board_millis();
    s_up_seq = 0;
    s_safe_latched = false;
    f405_rx_reset();
    return s288_bus_init() && imu_icm42688_init() && vl53_init();
}

static void apply_downlink(void)
{
    uint8_t buf[64];
    for (;;) {
        const int n = p4_uart_read(buf, sizeof(buf));
        if (n <= 0) {
            break;
        }
        for (int i = 0; i < n; ++i) {
            uint8_t cmd = 0;
            uint8_t seq = 0;
            const uint8_t *payload = NULL;
            size_t plen = 0;
            if (!f405_rx_feed(buf[i], &cmd, &payload, &plen, &seq)) {
                continue;
            }
            if (cmd != F405_CMD_JOINT_TARGET) {
                continue;
            }
            if (f405_unpack_joint_target(payload, plen, s_cmds)) {
                s_last_down_ms = board_millis();
                s_safe_latched = false;
            }
        }
    }
}

static void update_servos(bool safe)
{
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        const uint8_t id = F405_S288_IDS[i];
        s288_feedback_t raw;
        const float goal = safe ? s_last_pos[i] : s_cmds[i].pos_rad;
        const float kp = safe ? 0.0f : s_cmds[i].kp;
        const float kd = safe ? 0.0f : s_cmds[i].kd;
        const uint8_t mode = safe ? S288_MODE_LOCK : S288_MODE_FOC;

        if (s288_bus_cmd_fbk(id, mode, goal, kp, kd, &raw)) {
            s_last_pos[i] = raw.output_pos;
            s_fbk[i].pos_rad = raw.output_pos;
            s_fbk[i].vel_rad_s = raw.output_spd;
            s_fbk[i].tor_nm = raw.output_tor;
            s_fbk[i].temp_c = raw.temp_c;
            s_fbk[i].flags = 0;
            if (raw.timeout) {
                s_fbk[i].flags |= F405_JOINT_FLAG_TIMEOUT;
            }
        } else {
            s_fbk[i].pos_rad = s_last_pos[i];
            s_fbk[i].vel_rad_s = 0.0f;
            s_fbk[i].tor_nm = 0.0f;
            s_fbk[i].flags = F405_JOINT_FLAG_COMM_ERR;
            if (!safe) {
                s_last_pos[i] = goal;
            }
        }
    }
}

static void send_status(void)
{
    f405_status_t st;
    memset(&st, 0, sizeof(st));
    st.ts_ms = board_millis();

    imu_sample_t imu;
    if (imu_icm42688_read(&imu) && imu.valid) {
        st.ax_mps2 = imu.ax_mps2;
        st.ay_mps2 = imu.ay_mps2;
        st.az_mps2 = imu.az_mps2;
        st.gx_rad_s = imu.gx_rad_s;
        st.gy_rad_s = imu.gy_rad_s;
        st.gz_rad_s = imu.gz_rad_s;
    }

    uint16_t range = F405_RANGE_INVALID;
    if (!vl53_read_mm(&range)) {
        range = F405_RANGE_INVALID;
    }
    st.range_mm = range;

    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        st.joints[i] = s_fbk[i];
    }

    uint8_t frame[F405_UP_FRAME_LEN];
    if (f405_pack_status(s_up_seq++, &st, frame) == F405_UP_FRAME_LEN) {
        (void)p4_uart_write(frame, F405_UP_FRAME_LEN);
    }
}

void gateway_tick(void)
{
    apply_downlink();

    const uint32_t now = board_millis();
    const bool timed_out = (now - s_last_down_ms) > F405_DOWNLINK_TIMEOUT_MS;
    if (timed_out) {
        s_safe_latched = true;
    }

    update_servos(s_safe_latched);
    send_status();
}
