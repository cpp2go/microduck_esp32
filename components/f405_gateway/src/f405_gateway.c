// SPDX-License-Identifier: MIT

#include "f405_gateway.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"

#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
#include "driver/uart.h"
#include "microduck_pose.h"
#endif

static const char *kTag = "f405_gw";

#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE

static bool s_ready;
static SemaphoreHandle_t s_mux;
static f405_status_t s_status;
static bool s_have_status;
static int64_t s_last_rx_us;
static uint8_t s_tx_seq;
static float s_last_policy[MICRODUCK_POLICY_ACTION_LEN];
static float s_action_scale;
static float s_default_kp;
static float s_default_kd;
static f405_timeout_hook_t s_timeout_hook;
static void *s_timeout_user;
static bool s_timeout_latched;
static uint32_t s_tx_count;
static uint32_t s_rx_ok;
static uint32_t s_rx_crc_fail; /* reserved: parser drops bad CRC silently */
static uint32_t s_timeout_count;

static void lock_init(void)
{
    if (!s_mux) {
        s_mux = xSemaphoreCreateMutex();
    }
}

static float clip_joint(float rad)
{
    const float lim = MICRODUCK_JOINT_LIMIT_RAD;
    if (rad > lim) {
        return lim;
    }
    if (rad < -lim) {
        return -lim;
    }
    return rad;
}

static bool uart_write_all(const uint8_t *data, size_t len)
{
    int n = uart_write_bytes(CONFIG_MICRODUCK_F405_UART_NUM, data, len);
    return n == (int)len;
}

bool f405_gateway_init(void)
{
    lock_init();
    s_action_scale = CONFIG_MICRODUCK_F405_ACTION_SCALE_MILLI / 1000.0f;
    s_default_kp = CONFIG_MICRODUCK_F405_KP_CENTI / 100.0f;
    s_default_kd = CONFIG_MICRODUCK_F405_KD_CENTI / 100.0f;
    memset(s_last_policy, 0, sizeof(s_last_policy));
    memset(&s_status, 0, sizeof(s_status));
    s_have_status = false;
    s_last_rx_us = 0;
    s_timeout_latched = false;
    f405_rx_reset();

    uart_config_t cfg = {
        .baud_rate = CONFIG_MICRODUCK_F405_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(CONFIG_MICRODUCK_F405_UART_NUM, 1024, 512, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "uart_driver_install failed: %s", esp_err_to_name(err));
        return false;
    }
    ESP_ERROR_CHECK(uart_param_config(CONFIG_MICRODUCK_F405_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(CONFIG_MICRODUCK_F405_UART_NUM, CONFIG_MICRODUCK_F405_UART_TX_GPIO,
                                 CONFIG_MICRODUCK_F405_UART_RX_GPIO, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    s_ready = true;
    ESP_LOGI(kTag, "UART%d @ %d baud TX=%d RX=%d (P4↔F405)", CONFIG_MICRODUCK_F405_UART_NUM,
             CONFIG_MICRODUCK_F405_UART_BAUD, CONFIG_MICRODUCK_F405_UART_TX_GPIO,
             CONFIG_MICRODUCK_F405_UART_RX_GPIO);
    return true;
}

bool f405_gateway_ready(void) { return s_ready; }

void f405_gateway_deinit(void)
{
    if (!s_ready) {
        return;
    }
    uart_driver_delete(CONFIG_MICRODUCK_F405_UART_NUM);
    s_ready = false;
}

void f405_gateway_set_timeout_hook(f405_timeout_hook_t hook, void *user)
{
    s_timeout_hook = hook;
    s_timeout_user = user;
}

void f405_gateway_poll_rx(void)
{
    if (!s_ready) {
        return;
    }
    uint8_t buf[128];
    for (;;) {
        int n = uart_read_bytes(CONFIG_MICRODUCK_F405_UART_NUM, buf, sizeof(buf), 0);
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
            (void)seq;
            if (cmd != F405_CMD_STATUS) {
                continue;
            }
            f405_status_t st;
            if (!f405_unpack_status(payload, plen, &st)) {
                continue;
            }
            if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
                s_status = st;
                s_have_status = true;
                s_last_rx_us = esp_timer_get_time();
                s_rx_ok++;
                if (s_timeout_latched) {
                    s_timeout_latched = false;
                    ESP_LOGI(kTag, "uplink recovered");
                }
                xSemaphoreGive(s_mux);
            }
        }
    }

    /* Timeout / safety hook */
    const int64_t now = esp_timer_get_time();
    const int64_t timeout_us = (int64_t)CONFIG_MICRODUCK_F405_UPLINK_TIMEOUT_MS * 1000;
    bool fire = false;
    if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
        const bool stale =
            !s_have_status || (s_last_rx_us > 0 && (now - s_last_rx_us) > timeout_us);
        /* Also stale if enabled but never heard after start grace: treat as stale once
           timeout_ms after init if we already sent something. */
        if (stale && !s_timeout_latched && s_tx_count > 0) {
            s_timeout_latched = true;
            s_timeout_count++;
            fire = true;
        }
        xSemaphoreGive(s_mux);
    }
    if (fire && s_timeout_hook) {
        ESP_LOGW(kTag, "uplink timeout >%d ms — safety hook", CONFIG_MICRODUCK_F405_UPLINK_TIMEOUT_MS);
        s_timeout_hook(s_timeout_user);
    }
}

bool f405_gateway_uplink_stale(void)
{
    if (!s_ready) {
        return true;
    }
    const int64_t now = esp_timer_get_time();
    const int64_t timeout_us = (int64_t)CONFIG_MICRODUCK_F405_UPLINK_TIMEOUT_MS * 1000;
    bool stale = true;
    if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
        stale = !s_have_status || (now - s_last_rx_us) > timeout_us;
        xSemaphoreGive(s_mux);
    }
    return stale;
}

void f405_gateway_get_status(f405_status_t *out)
{
    if (!out) {
        return;
    }
    lock_init();
    if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
        *out = s_status;
        xSemaphoreGive(s_mux);
    }
}

bool f405_gateway_has_status(void)
{
    bool ok = false;
    if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
        ok = s_have_status;
        xSemaphoreGive(s_mux);
    }
    return ok;
}

bool f405_gateway_copy_imu(float gyro_out[3], float gravity_out[3])
{
    if (!gyro_out || !gravity_out || !s_have_status) {
        return false;
    }
    f405_status_t st;
    f405_gateway_get_status(&st);
    gyro_out[0] = st.gx_rad_s;
    gyro_out[1] = st.gy_rad_s;
    gyro_out[2] = st.gz_rad_s;
    const float ax = st.ax_mps2;
    const float ay = st.ay_mps2;
    const float az = st.az_mps2;
    const float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1e-3f) {
        gravity_out[0] = 0.0f;
        gravity_out[1] = 0.0f;
        gravity_out[2] = -1.0f;
    } else {
        /* Specific force +g on upright Z → projected gravity [0,0,-1]. */
        gravity_out[0] = -ax / n;
        gravity_out[1] = -ay / n;
        gravity_out[2] = -az / n;
    }
    return true;
}

bool f405_gateway_fill_servo_state(servo_state_t *out)
{
    if (!out || !s_have_status) {
        return false;
    }
    f405_status_t st;
    f405_gateway_get_status(&st);
    memset(out, 0, sizeof(*out));
    for (int j = 0; j < F405_NUM_JOINTS; ++j) {
        out->pos_rad[j] = st.joints[j].pos_rad;
        out->vel_rad_s[j] = st.joints[j].vel_rad_s;
        out->pos_rel[j] = st.joints[j].pos_rad - MICRODUCK_HOME_POSE[j];
    }
    memcpy(out->last_policy_action, s_last_policy, sizeof(s_last_policy));
    out->read_ok = s_rx_ok;
    out->torque_enabled = !s_timeout_latched;
    return true;
}

void f405_gateway_write_obs_proprio(float *obs61)
{
    if (!obs61) {
        return;
    }
    servo_state_t st;
    if (!f405_gateway_fill_servo_state(&st)) {
        for (int i = 0; i < MICRODUCK_POLICY_ACTION_LEN; ++i) {
            obs61[6 + i] = 0.0f;
            obs61[20 + i] = 0.0f;
            obs61[34 + i] = s_last_policy[i];
        }
        return;
    }
    float pos_pol[MICRODUCK_POLICY_ACTION_LEN];
    float vel_pol[MICRODUCK_POLICY_ACTION_LEN];
    microduck_policy_joints_from_phys(st.pos_rel, pos_pol);
    microduck_policy_joints_from_phys(st.vel_rad_s, vel_pol);
    for (int i = 0; i < MICRODUCK_POLICY_ACTION_LEN; ++i) {
        obs61[6 + i] = pos_pol[i];
        obs61[20 + i] = vel_pol[i];
        obs61[34 + i] = st.last_policy_action[i];
    }
}

bool f405_gateway_send_joint_cmds(const f405_joint_cmd_t cmds[F405_NUM_JOINTS])
{
    if (!s_ready || !cmds) {
        return false;
    }
    uint8_t frame[F405_DOWN_FRAME_LEN];
    const uint8_t seq = s_tx_seq++;
    if (f405_pack_joint_target(seq, cmds, frame) != F405_DOWN_FRAME_LEN) {
        return false;
    }
    if (!uart_write_all(frame, F405_DOWN_FRAME_LEN)) {
        return false;
    }
    s_tx_count++;
    return true;
}

bool f405_gateway_send_goals_rel(const float policy_action[MICRODUCK_POLICY_ACTION_LEN])
{
    if (!s_ready || !policy_action) {
        return false;
    }
    float scattered[MICRODUCK_NUM_JOINTS];
    microduck_scatter_policy_action(policy_action, scattered);
    f405_joint_cmd_t cmds[F405_NUM_JOINTS];
    for (int j = 0; j < F405_NUM_JOINTS; ++j) {
        cmds[j].pos_rad = clip_joint(MICRODUCK_HOME_POSE[j] + scattered[j] * s_action_scale);
        cmds[j].kp = s_default_kp;
        cmds[j].kd = s_default_kd;
        cmds[j].tor_nm = 0.0f;
    }
    if (xSemaphoreTake(s_mux, portMAX_DELAY) == pdTRUE) {
        memcpy(s_last_policy, policy_action, sizeof(s_last_policy));
        xSemaphoreGive(s_mux);
    }
    return f405_gateway_send_joint_cmds(cmds);
}

bool f405_gateway_send_safe_stop(void)
{
    f405_joint_cmd_t cmds[F405_NUM_JOINTS];
    f405_status_t st;
    const bool have = s_have_status;
    if (have) {
        f405_gateway_get_status(&st);
    }
    for (int j = 0; j < F405_NUM_JOINTS; ++j) {
        cmds[j].pos_rad = have ? st.joints[j].pos_rad : MICRODUCK_HOME_POSE[j];
        cmds[j].kp = 0.0f;
        cmds[j].kd = 0.0f;
        cmds[j].tor_nm = 0.0f;
    }
    return f405_gateway_send_joint_cmds(cmds);
}

uint32_t f405_gateway_tx_count(void) { return s_tx_count; }
uint32_t f405_gateway_rx_ok(void) { return s_rx_ok; }
uint32_t f405_gateway_rx_crc_fail(void) { return s_rx_crc_fail; }
uint32_t f405_gateway_timeout_count(void) { return s_timeout_count; }

#else /* !CONFIG_MICRODUCK_F405_GATEWAY_ENABLE */

bool f405_gateway_init(void)
{
    ESP_LOGI(kTag, "disabled in Kconfig");
    return false;
}
bool f405_gateway_ready(void) { return false; }
void f405_gateway_deinit(void) {}
void f405_gateway_set_timeout_hook(f405_timeout_hook_t hook, void *user)
{
    (void)hook;
    (void)user;
}
void f405_gateway_poll_rx(void) {}
bool f405_gateway_uplink_stale(void) { return true; }
void f405_gateway_get_status(f405_status_t *out)
{
    if (out) {
        memset(out, 0, sizeof(*out));
    }
}
bool f405_gateway_has_status(void) { return false; }
bool f405_gateway_copy_imu(float gyro_out[3], float gravity_out[3])
{
    (void)gyro_out;
    (void)gravity_out;
    return false;
}
bool f405_gateway_fill_servo_state(servo_state_t *out)
{
    (void)out;
    return false;
}
void f405_gateway_write_obs_proprio(float *obs61) { (void)obs61; }
bool f405_gateway_send_goals_rel(const float policy_action[MICRODUCK_POLICY_ACTION_LEN])
{
    (void)policy_action;
    return false;
}
bool f405_gateway_send_joint_cmds(const f405_joint_cmd_t cmds[F405_NUM_JOINTS])
{
    (void)cmds;
    return false;
}
bool f405_gateway_send_safe_stop(void) { return false; }
uint32_t f405_gateway_tx_count(void) { return 0; }
uint32_t f405_gateway_rx_ok(void) { return 0; }
uint32_t f405_gateway_rx_crc_fail(void) { return 0; }
uint32_t f405_gateway_timeout_count(void) { return 0; }

#endif /* CONFIG_MICRODUCK_F405_GATEWAY_ENABLE */
