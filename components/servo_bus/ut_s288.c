// SPDX-License-Identifier: MIT
//
// Unitree S288 / J288 on 1-Wire half-duplex 6 Mbps 8N1 bus.
// No SyncRead/Write — each joint is a 20 B command → 26 B feedback round-trip.
// Transport:
//   - SPI bitstream (default for S288): synthesizes 6 Mbps 8N1 via ESP32-P4 SPI master.
//   - Hardware UART (legacy/optional): capped at 5 Mbps on ESP32-P4 (SOC_UART_BITRATE_MAX).

#include "ut_s288.h"

#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"
#include "ut_s288_codec.h"

#if defined(CONFIG_MICRODUCK_SERVO_S288_TRANSPORT_SPI) && CONFIG_MICRODUCK_SERVO_S288_TRANSPORT_SPI
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "soc/soc_caps.h"
#include "ut_s288_spi_bitstream.h"
#else
#include "driver/uart.h"
#include "esp_timer.h"
#endif

static const char *kTag = "ut_s288";
static bool s_up;
static float s_kp = 10.0f;
static float s_kd = 1.0f;
static float s_last_goal[16];

#if defined(CONFIG_MICRODUCK_SERVO_S288_TRANSPORT_SPI) && CONFIG_MICRODUCK_SERVO_S288_TRANSPORT_SPI

/* ESP32-P4 GP-SPI2 IOMUX max clock is 80 MHz; GPIO Matrix practical cap is 40 MHz. */
#define UT_S288_SPI_MAX_HZ 80000000ULL
#define UT_S288_SPI_GPIO_MATRIX_WARN_HZ 40000000ULL
/* ESP32-P4 GDMA single SPI transaction limit: (1 << 18) - 1 bits = 262143 bits. */
#define UT_S288_SPI_DMA_MAX_BYTES 32767u
/* 1 byte of idle-high (0xFF) before TX start bit avoids false falling edges on OE enable. */
#define UT_S288_SPI_TX_PREAMBLE_BYTES 1u

static spi_device_handle_t s_spi;
static uint8_t *s_tx_buf;
static uint8_t *s_rx_buf;
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
static uint8_t *s_idle_tx_buf;
#endif
static size_t s_tx_cmd_bytes;
static size_t s_tx_total_bytes;
static size_t s_rx_window_bytes;
static uint8_t s_oversample;

static size_t align_up_64(size_t n)
{
    return (n + 63u) & ~(size_t)63u;
}

#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
static inline void spi_dir_set_tx(bool enable_tx)
{
#if defined(CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_ACTIVE_LOW) && CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_ACTIVE_LOW
    const int level = enable_tx ? 0 : 1;
#else
    const int level = enable_tx ? 1 : 0;
#endif
    gpio_set_level((gpio_num_t)CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO, level);
}
#endif

static void spi_free_buffers(void)
{
    if (s_tx_buf) {
        heap_caps_free(s_tx_buf);
        s_tx_buf = NULL;
    }
    if (s_rx_buf) {
        heap_caps_free(s_rx_buf);
        s_rx_buf = NULL;
    }
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
    if (s_idle_tx_buf) {
        heap_caps_free(s_idle_tx_buf);
        s_idle_tx_buf = NULL;
    }
#endif
}

static bool transport_init(void)
{
    const uint32_t baud = (uint32_t)CONFIG_MICRODUCK_SERVO_UART_BAUD;
    const uint8_t os = (uint8_t)CONFIG_MICRODUCK_SERVO_S288_SPI_OVERSAMPLE;
    if (!ut_s288_spi_oversample_valid(os)) {
        ESP_LOGE(kTag, "Invalid SPI oversample factor %u (supported: 1, 2, 4, 8)", (unsigned)os);
        return false;
    }

    const uint64_t spi_hz = (uint64_t)baud * (uint64_t)os;
    if (baud == 0u || spi_hz > UT_S288_SPI_MAX_HZ) {
        ESP_LOGE(kTag, "SPI clock %llu Hz (baud=%lu * os=%u) exceeds ESP32-P4 SPI limit (%llu Hz)",
                 (unsigned long long)spi_hz, (unsigned long)baud, (unsigned)os,
                 (unsigned long long)UT_S288_SPI_MAX_HZ);
        return false;
    }
    if (spi_hz > UT_S288_SPI_GPIO_MATRIX_WARN_HZ) {
        ESP_LOGW(kTag, "SPI clock %llu Hz exceeds 40 MHz GPIO Matrix guideline; native SPI IOMUX pins required",
                 (unsigned long long)spi_hz);
    }

    s_oversample = os;
    s_tx_cmd_bytes = ut_s288_spi_encoded_bytes(UT_S288_CMD_LEN, os);
    s_tx_total_bytes = UT_S288_SPI_TX_PREAMBLE_BYTES + s_tx_cmd_bytes;
    s_rx_window_bytes = ut_s288_spi_window_bytes(baud, os, (uint32_t)CONFIG_MICRODUCK_SERVO_S288_SPI_RX_WINDOW_US);

#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
    const size_t tx_alloc_bytes = s_tx_total_bytes;
    const size_t rx_alloc_bytes = s_rx_window_bytes;
    const size_t max_xfer_bytes = (s_rx_window_bytes > s_tx_total_bytes) ? s_rx_window_bytes : s_tx_total_bytes;
#else
    const size_t full_xfer_bytes = s_tx_total_bytes + s_rx_window_bytes;
    const size_t tx_alloc_bytes = full_xfer_bytes;
    const size_t rx_alloc_bytes = full_xfer_bytes;
    const size_t max_xfer_bytes = full_xfer_bytes;
#endif

    if (max_xfer_bytes == 0u || max_xfer_bytes > UT_S288_SPI_DMA_MAX_BYTES) {
        ESP_LOGE(kTag, "SPI transfer size %u B exceeds DMA single-transaction limit (%u B); reduce RX window or oversample",
                 (unsigned)max_xfer_bytes, (unsigned)UT_S288_SPI_DMA_MAX_BYTES);
        return false;
    }

    s_tx_buf = (uint8_t *)heap_caps_aligned_alloc(64, align_up_64(tx_alloc_bytes), MALLOC_CAP_DMA);
    s_rx_buf = (uint8_t *)heap_caps_aligned_alloc(64, align_up_64(rx_alloc_bytes), MALLOC_CAP_DMA);
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
    s_idle_tx_buf = (uint8_t *)heap_caps_aligned_alloc(64, align_up_64(s_rx_window_bytes), MALLOC_CAP_DMA);
    if (!s_tx_buf || !s_rx_buf || !s_idle_tx_buf) {
#else
    if (!s_tx_buf || !s_rx_buf) {
#endif
        ESP_LOGE(kTag, "Failed to allocate SPI DMA buffers (%u B)", (unsigned)max_xfer_bytes);
        spi_free_buffers();
        return false;
    }
    /* Keep idle-high (0xFF) across preamble and RX clocking tail. */
    memset(s_tx_buf, 0xFF, tx_alloc_bytes);
    memset(s_rx_buf, 0x00, rx_alloc_bytes);
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
    memset(s_idle_tx_buf, 0xFF, s_rx_window_bytes);

    /* Preset direction GPIO to RX/Hi-Z before enabling output driver to avoid bus glitches. */
    spi_dir_set_tx(false);
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    spi_dir_set_tx(false);
#endif

    spi_bus_config_t bus = {0};
    bus.mosi_io_num = CONFIG_MICRODUCK_SERVO_S288_SPI_MOSI_GPIO;
    bus.miso_io_num = CONFIG_MICRODUCK_SERVO_S288_SPI_MISO_GPIO;
    bus.sclk_io_num = CONFIG_MICRODUCK_SERVO_S288_SPI_SCLK_GPIO;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = (int)max_xfer_bytes;

    const spi_host_device_t host = (spi_host_device_t)CONFIG_MICRODUCK_SERVO_S288_SPI_HOST;
    if (host < SPI2_HOST || host >= SPI_HOST_MAX) {
        ESP_LOGE(kTag, "Invalid SPI host %d (expected %d..%d)", (int)host, (int)SPI2_HOST, (int)(SPI_HOST_MAX - 1));
        spi_free_buffers();
        return false;
    }
    esp_err_t err = spi_bus_initialize(host, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(kTag, "SPI%d bus init failed: %s", CONFIG_MICRODUCK_SERVO_S288_SPI_HOST, esp_err_to_name(err));
        spi_free_buffers();
        return false;
    }

    spi_device_interface_config_t dev = {0};
    dev.clock_speed_hz = (int)spi_hz;
#if defined(SOC_SPI_SUPPORT_CLK_SPLL) && SOC_SPI_SUPPORT_CLK_SPLL
    /* On ESP32-P4, 480 MHz SPLL divides cleanly to 6 / 12 / 24 / 48 MHz. */
    dev.clock_source = SPI_CLK_SRC_SPLL;
#endif
    dev.mode = 0;
    dev.spics_io_num = -1;
    dev.queue_size = 1;

    err = spi_bus_add_device(host, &dev, &s_spi);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "SPI%d add device @ %llu Hz failed: %s", CONFIG_MICRODUCK_SERVO_S288_SPI_HOST,
                 (unsigned long long)spi_hz, esp_err_to_name(err));
        spi_free_buffers();
        return false;
    }

    ESP_LOGI(kTag,
             "Unitree S288 SPI host=%d MOSI=%d MISO=%d SCLK=%d DIR=%d @ %llu Hz (%lu bps x%u, rx_win=%d us / %u B)",
             CONFIG_MICRODUCK_SERVO_S288_SPI_HOST, CONFIG_MICRODUCK_SERVO_S288_SPI_MOSI_GPIO,
             CONFIG_MICRODUCK_SERVO_S288_SPI_MISO_GPIO, CONFIG_MICRODUCK_SERVO_S288_SPI_SCLK_GPIO,
             CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO, (unsigned long long)spi_hz, (unsigned long)baud,
             (unsigned)os, CONFIG_MICRODUCK_SERVO_S288_SPI_RX_WINDOW_US, (unsigned)s_rx_window_bytes);
    return true;
}

static bool transport_exchange(const uint8_t cmd[UT_S288_CMD_LEN], uint8_t id, ut_s288_feedback_t *fbk)
{
    if (!s_spi || !s_tx_buf || !s_rx_buf) {
        return false;
    }

    s_tx_buf[0] = 0xFFu;
    size_t encoded_bits = 0;
    const size_t encoded_bytes =
        ut_s288_spi_encode(cmd, UT_S288_CMD_LEN, s_oversample, s_tx_buf + UT_S288_SPI_TX_PREAMBLE_BYTES,
                           s_tx_cmd_bytes, &encoded_bits);
    if (encoded_bytes != s_tx_cmd_bytes) {
        return false;
    }

    if (spi_device_acquire_bus(s_spi, portMAX_DELAY) != ESP_OK) {
        return false;
    }

    if (id == 15) {
        /* Broadcast — TX only, no response expected. */
        spi_transaction_t t_tx = {0};
        t_tx.length = s_tx_total_bytes * 8u;
        t_tx.tx_buffer = s_tx_buf;
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
        spi_dir_set_tx(true);
#endif
        const esp_err_t err = spi_device_polling_transmit(s_spi, &t_tx);
#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
        spi_dir_set_tx(false);
#endif
        spi_device_release_bus(s_spi);
        return err == ESP_OK;
    }

#if CONFIG_MICRODUCK_SERVO_S288_SPI_DIR_GPIO >= 0
    /* Two-phase TX -> Hi-Z -> RX so external tri-state buffer (e.g. 74LVC1G125) releases the bus.
     * MISO samples during TX (self-echo) are discarded by omitting rx_buffer on t_tx. */
    spi_transaction_t t_tx = {0};
    t_tx.length = s_tx_total_bytes * 8u;
    t_tx.tx_buffer = s_tx_buf;

    spi_transaction_t t_rx = {0};
    t_rx.length = s_rx_window_bytes * 8u;
    t_rx.tx_buffer = s_idle_tx_buf;
    t_rx.rx_buffer = s_rx_buf;

    spi_dir_set_tx(true);
    esp_err_t err = spi_device_polling_transmit(s_spi, &t_tx);
    spi_dir_set_tx(false);
    if (err == ESP_OK) {
        err = spi_device_polling_transmit(s_spi, &t_rx);
    }
    spi_device_release_bus(s_spi);
    if (err != ESP_OK) {
        return false;
    }

    const size_t rx_bytes = s_rx_window_bytes;
    const size_t skip_bits = 0u;
#else
    /* Single seamless full-duplex transaction: TX waveform followed immediately by idle-high 0xFF
     * clocking window. Discard MISO echo samples covering the TX portion before decoding. */
    const size_t full_bytes = s_tx_total_bytes + s_rx_window_bytes;
    spi_transaction_t t = {0};
    t.length = full_bytes * 8u;
    t.tx_buffer = s_tx_buf;
    t.rx_buffer = s_rx_buf;

    const esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    spi_device_release_bus(s_spi);
    if (err != ESP_OK) {
        return false;
    }

    const size_t rx_bytes = full_bytes;
    const size_t skip_bits = UT_S288_SPI_TX_PREAMBLE_BYTES * 8u + encoded_bits;
#endif

    ut_s288_feedback_t parsed;
    if (!ut_s288_spi_decode_feedback(s_rx_buf, rx_bytes, skip_bits, s_oversample, (int)id, NULL, &parsed)) {
        return false;
    }
    if (fbk) {
        *fbk = parsed;
    }
    return true;
}

#else /* Hardware UART transport */

static void uart_tx(const uint8_t *data, size_t len)
{
#if CONFIG_MICRODUCK_SERVO_DIR_GPIO >= 0
    gpio_set_level((gpio_num_t)CONFIG_MICRODUCK_SERVO_DIR_GPIO, 1);
#endif
    uart_write_bytes(CONFIG_MICRODUCK_SERVO_UART_NUM, data, len);
    uart_wait_tx_done(CONFIG_MICRODUCK_SERVO_UART_NUM, pdMS_TO_TICKS(10));
#if CONFIG_MICRODUCK_SERVO_DIR_GPIO >= 0
    gpio_set_level((gpio_num_t)CONFIG_MICRODUCK_SERVO_DIR_GPIO, 0);
#endif
}

static int rx_exact(uint8_t *buf, int need, int timeout_ms)
{
    int got = 0;
    const int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (got < need && esp_timer_get_time() < deadline) {
        int n = uart_read_bytes(CONFIG_MICRODUCK_SERVO_UART_NUM, buf + got, need - got, pdMS_TO_TICKS(1));
        if (n > 0) {
            got += n;
        }
    }
    return got;
}

static bool transport_init(void)
{
#if CONFIG_MICRODUCK_SERVO_DIR_GPIO >= 0
    gpio_config_t io = {.pin_bit_mask = 1ULL << CONFIG_MICRODUCK_SERVO_DIR_GPIO,
                        .mode = GPIO_MODE_OUTPUT,
                        .pull_up_en = 0,
                        .pull_down_en = 0,
                        .intr_type = GPIO_INTR_DISABLE};
    gpio_config(&io);
    gpio_set_level((gpio_num_t)CONFIG_MICRODUCK_SERVO_DIR_GPIO, 0);
#endif
    uart_config_t cfg = {
        .baud_rate = CONFIG_MICRODUCK_SERVO_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(CONFIG_MICRODUCK_SERVO_UART_NUM, 4096, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "UART%d driver install failed: %s", CONFIG_MICRODUCK_SERVO_UART_NUM, esp_err_to_name(err));
        return false;
    }
    err = uart_param_config(CONFIG_MICRODUCK_SERVO_UART_NUM, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(kTag,
                 "UART%d param config @ %d failed (%s); ESP32-P4 HW UART max is 5 Mbps — use SPI bitstream for 6 Mbps",
                 CONFIG_MICRODUCK_SERVO_UART_NUM, CONFIG_MICRODUCK_SERVO_UART_BAUD, esp_err_to_name(err));
        uart_driver_delete(CONFIG_MICRODUCK_SERVO_UART_NUM);
        return false;
    }
    err = uart_set_pin(CONFIG_MICRODUCK_SERVO_UART_NUM, CONFIG_MICRODUCK_SERVO_TX_GPIO,
                       CONFIG_MICRODUCK_SERVO_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(kTag, "UART%d set pin failed: %s", CONFIG_MICRODUCK_SERVO_UART_NUM, esp_err_to_name(err));
        uart_driver_delete(CONFIG_MICRODUCK_SERVO_UART_NUM);
        return false;
    }
    ESP_LOGI(kTag, "Unitree S288 UART%d @ %d (ESP32-P4 HW UART capped at 5 Mbps)",
             CONFIG_MICRODUCK_SERVO_UART_NUM, CONFIG_MICRODUCK_SERVO_UART_BAUD);
    return true;
}

static bool transport_exchange(const uint8_t cmd[UT_S288_CMD_LEN], uint8_t id, ut_s288_feedback_t *fbk)
{
    uart_flush_input(CONFIG_MICRODUCK_SERVO_UART_NUM);
    uart_tx(cmd, UT_S288_CMD_LEN);
    if (id == 15) {
        return true; /* broadcast — no response */
    }
    uint8_t raw[UT_S288_FBK_LEN];
    if (rx_exact(raw, UT_S288_FBK_LEN, 5) != UT_S288_FBK_LEN) {
        return false;
    }
    /* Resync if leading bytes wrong (bus noise). */
    if (raw[0] != 0xFC || raw[1] != 0xEE) {
        int shift = -1;
        for (int i = 0; i < UT_S288_FBK_LEN - 1; ++i) {
            if (raw[i] == 0xFC && raw[i + 1] == 0xEE) {
                shift = i;
                break;
            }
        }
        if (shift <= 0) {
            return false;
        }
        memmove(raw, raw + shift, (size_t)(UT_S288_FBK_LEN - shift));
        if (rx_exact(raw + (UT_S288_FBK_LEN - shift), shift, 3) != shift) {
            return false;
        }
    }
    ut_s288_feedback_t parsed;
    if (!ut_s288_parse_feedback(raw, &parsed)) {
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

#endif /* CONFIG_MICRODUCK_SERVO_S288_TRANSPORT_SPI */

static bool cmd_fbk(uint8_t id, uint8_t mode, float goal_rad, float kp, float kd, ut_s288_feedback_t *fbk)
{
    uint8_t cmd[UT_S288_CMD_LEN];
    ut_s288_build_control(id, mode, true, 0.0f, 0.0f, goal_rad, kp, kd, cmd);
    return transport_exchange(cmd, id, fbk);
}

bool ut_s288_bus_init(void)
{
    if (s_up) {
        return true;
    }
    if (!transport_init()) {
        return false;
    }
    memset(s_last_goal, 0, sizeof(s_last_goal));
    s_up = true;
    return true;
}

int ut_s288_ping(uint8_t id)
{
    ut_s288_feedback_t fbk;
    return cmd_fbk(id, UT_S288_MODE_FOC, s_last_goal[id & 15], 0.0f, 0.0f, &fbk) ? 1 : 0;
}

bool ut_s288_configure_servo(uint8_t id, float kp, float kd)
{
    s_kp = kp;
    s_kd = kd;
    ut_s288_feedback_t fbk;
    /* Soft hold at current goal with configured gains. */
    return cmd_fbk(id, UT_S288_MODE_FOC, s_last_goal[id & 15], s_kp, s_kd, &fbk);
}

bool ut_s288_set_torque_enable(uint8_t id, bool on)
{
    ut_s288_feedback_t fbk;
    if (on) {
        return cmd_fbk(id, UT_S288_MODE_FOC, s_last_goal[id & 15], s_kp, s_kd, &fbk);
    }
    return cmd_fbk(id, UT_S288_MODE_LOCK, s_last_goal[id & 15], 0.0f, 0.0f, &fbk);
}

bool ut_s288_sync_read_pv(const uint8_t *ids, int n, float *pos_rad, float *vel_rad_s)
{
    if (!ids || !pos_rad || !vel_rad_s || n <= 0) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        const uint8_t id = ids[i];
        ut_s288_feedback_t fbk;
        if (!cmd_fbk(id, UT_S288_MODE_FOC, s_last_goal[id & 15], s_kp, s_kd, &fbk)) {
            return false;
        }
        pos_rad[i] = fbk.output_pos;
        vel_rad_s[i] = fbk.output_spd;
    }
    return true;
}

bool ut_s288_sync_write_goal_rad(const uint8_t *ids, const float *goal_rad, int n)
{
    if (!ids || !goal_rad || n <= 0) {
        return false;
    }
    for (int i = 0; i < n; ++i) {
        const uint8_t id = ids[i];
        s_last_goal[id & 15] = goal_rad[i];
        ut_s288_feedback_t fbk;
        if (!cmd_fbk(id, UT_S288_MODE_FOC, goal_rad[i], s_kp, s_kd, &fbk)) {
            return false;
        }
    }
    return true;
}
