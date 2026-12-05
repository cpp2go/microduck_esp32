/*
 * SPDX-FileCopyrightText: 2026 ESP-Duck Authors
 * SPDX-License-Identifier: MIT
 *
 * microduck_esp32 — main entry point (ESP32-P4).
 *
 * Boots, verifies the active policy against FP32 ONNX-Runtime golden vectors,
 * runs a 50 Hz inference loop fed by the ICM-42688 (SPI) when present (gyro +
 * projected gravity; 15-joint servo bus fills obs[6:48] per duck-control/obs.rs),
 * and exposes an interactive shell over native USB with runtime policy switching.
 */

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "cmd_bus.h"
#include "cmd_link.h"
#include "f405_gateway.h"
#include "servo_bus.h"
#include "duck_policy.hpp"
#include "emotion.h"
#include "imu.h"
#include "loop_validate.h"
#include "policy_output.h"
#include "posture.h"
#include "safety.h"
#include "shell.h"
#include "skills.h"
#include "sound.h"
#include "theremin.h"
#include "tof.h"
#include "vision.h"
#include "voice_control.h"
#include "voice_match.h"

static const char *kTag = "main";

// ---------------------------------------------------------------------------
// Golden-vector self-test
// ---------------------------------------------------------------------------
// Every baked policy carries FP32 ONNX-Runtime reference I/O in two halves:
// [0, N/2) uniform random (off-distribution, actions can be large — gate on
// relative fidelity), [N/2, N) around norm_mean (a still robot outputs
// near-zero actions, where relL2 is meaningless — gate on absolute error
// relative to S, the policy's own output scale = mean |a| over the random
// half). Each half is gated by the metric that can actually fail there.
namespace {

struct QMetrics {
    double cos, rel_l2, max_abs;
};

constexpr double kPassCosRand = 0.998;
constexpr double kPassRelL2Rand = 0.08;
constexpr double kPassAbsStill = 0.02; // fraction of S

QMetrics Score(const float *act, const float *ref, int n) {
    double dot = 0, na = 0, nb = 0, l2 = 0, maxabs = 0;
    for (int j = 0; j < n; ++j) {
        const double a = act[j], b = ref[j];
        dot += a * b;
        na += a * a;
        nb += b * b;
        l2 += (a - b) * (a - b);
        maxabs = std::max(maxabs, std::fabs(a - b));
    }
    return {dot / (std::sqrt(na) * std::sqrt(nb) + 1e-12),
            std::sqrt(l2) / (std::sqrt(nb) + 1e-12), maxabs};
}

bool Passes(const QMetrics &m, double scale, bool random_half) {
    return random_half ? (m.cos >= kPassCosRand && m.rel_l2 <= kPassRelL2Rand)
                       : (m.max_abs <= kPassAbsStill * scale);
}

/// Scores `model` against its own golden vectors; returns per-half worst
/// metrics, the model's action scale, and overall pass.
bool GoldenSelfTest(const duck::Model &model, QMetrics *worst_rand,
                    QMetrics *worst_still, double *scale_out) {
    static float ws[2 * duck::kMaxHidden];
    float act[duck::kMaxHidden];
    const int half = model.golden_count / 2;
    double scale_acc = 0.0;
    for (int v = 0; v < half; ++v) {
        double s = 0;
        for (int j = 0; j < model.act_len; ++j) {
            s += static_cast<double>(model.golden_act[v * model.act_len + j]) *
                 model.golden_act[v * model.act_len + j];
        }
        scale_acc += std::sqrt(s);
    }
    const double scale = scale_acc / half;
    *scale_out = scale;

    bool all_pass = true;
    *worst_rand = {2.0, 0.0, 0.0};
    *worst_still = {2.0, 0.0, 0.0};
    for (int v = 0; v < model.golden_count; ++v) {
        duck::SetModel(&model); // self-test runs on its own workspace; keep active consistent
        duck::Run(model.golden_obs + v * model.obs_len, act, ws);
        const bool rand_half = v < half;
        QMetrics m = Score(act, model.golden_act + v * model.act_len, model.act_len);
        if (!Passes(m, scale, rand_half)) all_pass = false;
        QMetrics *w = rand_half ? worst_rand : worst_still;
        w->cos = std::min(w->cos, m.cos);
        w->rel_l2 = std::max(w->rel_l2, m.rel_l2);
        w->max_abs = std::max(w->max_abs, m.max_abs);
    }
    return all_pass;
}

// ---------------------------------------------------------------------------
// 50 Hz inference loop (on-device INT8 — same role as robotd + duck-control)
// ---------------------------------------------------------------------------
// Order matches pollen-robotics/microduck robotd Controller::step:
//   IMU → Feetech SyncRead proprio → cmd block → INT8 policy → SyncWrite goals.
// Inference runs entirely on ESP32-P4 (baked duck_policy); host only bakes/tests.
struct LoopStats {
    std::atomic<bool> running{false};
    std::atomic<int64_t> min_us{INT64_MAX}; // fastest pass in the window
    std::atomic<int64_t> max_us{0};         // slowest pass in the window
    std::atomic<int64_t> sum_us{0};         // for the average
    std::atomic<int64_t> misses{0};         // ticks where a pass alone blew 20 ms
    std::atomic<int64_t> ticks{0};
};

// 4 KiB workspace (2 x 512 floats), static because the task is pinned and the
// ping-pong buffers are carved out of it once. Sized for the widest official
// policy; every baked model fits.
LoopStats g_loop;
float g_obs_ws[2 * duck::kMaxHidden];
fall_predictor_t g_fall;
safety_state_t g_safety;
loop_validate_t g_loop_val;
std::atomic<bool> g_limp{false};

#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
static void OnF405UplinkTimeout(void *) {
    ESP_LOGW(kTag, "F405 uplink timeout — safe-stop + limp");
    (void)f405_gateway_send_safe_stop();
    g_limp.store(true);
}
#endif

/// Core-1 task: IMU + servo feedback -> 61D obs -> skills net -> policy -> goals @ 50 Hz.
void PolicyTask(void *) {
    float obs[duck::kMaxHidden] = {0};
    TickType_t next_wake = xTaskGetTickCount();
    int64_t window_ticks = 0;
    constexpr float kDt = 0.02f;

    while (g_loop.running.load(std::memory_order_relaxed)) {
        int64_t t0 = esp_timer_get_time();
        float gyro[3], grav[3];
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE && CONFIG_MICRODUCK_F405_USE_IN_LOOP
        const bool use_f405 = f405_gateway_ready();
        if (use_f405) {
            f405_gateway_poll_rx();
        }
#else
        const bool use_f405 = false;
#endif
        if (use_f405 && f405_gateway_copy_imu(gyro, grav)) {
            /* IMU from F405 uplink 0x81 */
        } else if (imu::FastTaskRunning()) {
            imu::Snapshot(gyro, grav);
        } else {
            imu::Poll();
            const float *g = imu::GyroRad();
            const float *p = imu::ProjGravity();
            for (int i = 0; i < 3; ++i) {
                gyro[i] = g[i];
                grav[i] = p[i];
            }
        }
        for (int i = 0; i < 3; ++i) {
            obs[i] = gyro[i];
            obs[3 + i] = grav[i];
        }

        const bool falling = fall_predictor_observe(&g_fall, gyro, grav, kDt);
        (void)safety_observe_gravity(&g_safety, grav[2], kDt);
        if (falling) {
            g_limp.store(true);
            fall_predictor_reset(&g_fall);
            ESP_LOGW(kTag, "fall predictor fired — limp");
        }
        if (!safety_fallen(&g_safety) && g_limp.load()) {
            /* clear limp once upright again */
            g_limp.store(false);
        }

        if (use_f405) {
            f405_gateway_write_obs_proprio(obs);
        } else {
            (void)servo_bus_poll(nullptr);
            servo_bus_write_obs_proprio(obs);
        }
        float act[duck::kMaxHidden];
        cmd_bus_apply_to_obs(obs);

        skill_command_t scmd{};
        scmd.twist[0] = obs[48];
        scmd.twist[1] = obs[49];
        scmd.twist[2] = obs[50];
        scmd.body_active = false;
        scmd.twist_stand_thresh = 0.05f;
        skill_step_t step{};
        skills_step(&scmd, kDt, &step);
        (void)skills_apply_net(&step);
        obs[48] = step.effective_twist[0];
        obs[49] = step.effective_twist[1];
        obs[50] = step.effective_twist[2];

#if CONFIG_MICRODUCK_TOF_ENABLE && CONFIG_MICRODUCK_TOF_GATE_IN_LOOP
        {
            tof_obstacle_t gate{};
            tof_obstacle_update(&gate);
            float twist[3] = {obs[48], obs[49], obs[50]};
            tof_obstacle_apply_twist(&gate, twist);
            obs[48] = twist[0];
            obs[49] = twist[1];
            obs[50] = twist[2];
            if (theremin_active()) {
                theremin_note_t note = theremin_from_ahead_m(gate.ahead_m);
                /* mouth slot is not in 14D act; keep note for shell/status */
                (void)note;
            }
        }
#endif

        emotion_pose_t emo{};
        emotion_step(kDt, &emo);
        if (emo.active) {
            /* Overlay head intent slots in command block region when emotion plays. */
            obs[51] = emo.neck;
            obs[52] = emo.head_pitch;
            obs[53] = emo.head_yaw;
            obs[54] = emo.head_roll;
        }

        duck::Run(obs, act, g_obs_ws);
        float published[MICRODUCK_ACT_DIM];
        for (int j = 0; j < MICRODUCK_ACT_DIM; ++j) {
            published[j] = act[j] * step.action_scale;
        }
        if (g_limp.load()) {
            for (int j = 0; j < MICRODUCK_ACT_DIM; ++j) {
                published[j] *= 0.25f; /* soft limp like gain_limp */
            }
        }
        (void)safety_clamp_targets(published, MICRODUCK_ACT_DIM);
        microduck_policy_set_actions(published);
        if (use_f405) {
            (void)f405_gateway_send_goals_rel(published);
            if (f405_gateway_uplink_stale() && g_limp.load()) {
                (void)f405_gateway_send_safe_stop();
            }
        } else {
            (void)servo_bus_write_goals_rel(published);
        }
        int64_t dt = esp_timer_get_time() - t0;
        loop_validate_record(&g_loop_val, dt);
        (void)window_ticks;

        int64_t prev_min = g_loop.min_us.load(std::memory_order_relaxed);
        while (dt < prev_min && !g_loop.min_us.compare_exchange_weak(prev_min, dt)) {}
        int64_t prev_max = g_loop.max_us.load(std::memory_order_relaxed);
        while (dt > prev_max && !g_loop.max_us.compare_exchange_weak(prev_max, dt)) {}
        g_loop.sum_us.fetch_add(dt, std::memory_order_relaxed);
        if (dt > 20000) g_loop.misses.fetch_add(1, std::memory_order_relaxed);
        g_loop.ticks.fetch_add(1, std::memory_order_relaxed);
        ++window_ticks;

        vTaskDelayUntil(&next_wake, pdMS_TO_TICKS(20));
    }
    vTaskDelete(nullptr);
}

void StartPolicyLoop() {
    if (g_loop.running.exchange(true)) return;
    g_loop.min_us = INT64_MAX;
    g_loop.max_us = 0;
    g_loop.sum_us = 0;
    g_loop.misses = 0;
    g_loop.ticks = 0;
    loop_validate_reset(&g_loop_val, 20000);
    // Core 1 keeps the shell REPL responsive on core 0 (P4 is dual-core RISC-V).
    xTaskCreatePinnedToCore(PolicyTask, "policy", 12288, nullptr, 5, nullptr, 1);
}

void StopPolicyLoop() { g_loop.running = false; }

// ---------------------------------------------------------------------------
// Shell commands
// ---------------------------------------------------------------------------
// Registered below as two console commands: `info` and `policy` (with
// subcommands — esp_console names are single tokens, so "policy test" as a
// NAME would be rejected; the dispatch happens in CmdPolicy instead).

/// Chip, flash, PSRAM, weight placement and the active policy's report. Also
/// the quickest way to answer "where do the weights live" on a new board:
/// PSRAM-backed rodata means the fast pass; flash means ~3x slower.
int CmdInfo(int, char **) {
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash_mb = 0;
    esp_flash_get_size(nullptr, &flash_mb);
    const size_t psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    const uintptr_t w = reinterpret_cast<uintptr_t>(duck::CurrentModel()->layers[0].wq);
    const char *chip_name = "ESP32";
#if CONFIG_IDF_TARGET_ESP32P4
    chip_name = "ESP32-P4";
#elif CONFIG_IDF_TARGET_ESP32S3
    chip_name = "ESP32-S3";
#endif
    printf("chip        : %s rev %d, %d cores @ %d MHz\n", chip_name, chip.revision,
           chip.cores, CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    printf("flash       : %" PRIu32 " MB\n", flash_mb / (1024 * 1024));
    printf("psram       : %zu KB %s\n", psram / 1024,
           psram > 0 ? "" : "(MISSING — a fast pass is not reachable without it)");
    // Weight placement: infer from Kconfig — vaddr alone is not trustworthy on
    // either S3 (SPIRAM_RODATA) or P4 (XIP from PSRAM).
#if defined(CONFIG_SPIRAM_RODATA) && CONFIG_SPIRAM_RODATA
    printf("weights     : PSRAM-backed rodata @ 0x%08" PRIXPTR " (SPIRAM_RODATA)\n", w);
#elif defined(CONFIG_SPIRAM_XIP_FROM_PSRAM) && CONFIG_SPIRAM_XIP_FROM_PSRAM
    printf("weights     : PSRAM/XIP rodata @ 0x%08" PRIXPTR " (SPIRAM_XIP_FROM_PSRAM)\n", w);
#else
    printf("weights     : flash @ 0x%08" PRIXPTR " (expect slower passes)\n", w);
#endif
    printf("active model: '%s' of %d baked\n",
           duck::CurrentModel()->name, duck::kModelCount);
    printf("model       : obs %d -> act %d, %d layers, workspace %zu floats\n",
           duck::CurrentModel()->obs_len, duck::CurrentModel()->act_len,
           duck::CurrentModel()->n_layers, duck::WorkspaceFloats());
    return 0;
}

/// `policy test`: replay the ACTIVE model's golden vectors on-device and print
/// per-half worst metrics plus the verdict. Exit code gates scripts.
int CmdPolicyTest(int, char **) {
    const duck::Model *m = duck::CurrentModel();
    printf("replaying %d golden vectors of '%s' (INT8 vs FP32 reference)...\n",
           m->golden_count, m->name);
    QMetrics wr, ws;
    double scale = 0.0;
    const bool pass = GoldenSelfTest(*m, &wr, &ws, &scale);
    printf("random   (off-distribution): cos %.6f (>= %.3f)  relL2 %.5f (<= %.2f)\n",
           wr.cos, kPassCosRand, wr.rel_l2, kPassRelL2Rand);
    printf("standing (scale %.2f)      : maxabs %.4f (<= %.2f%% of scale)\n",
           scale, ws.max_abs, kPassAbsStill * 100.0);
    printf("verdict: %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}

/// `policy bench [n]`: exclusive timing of n forwards (avg/min/max). Stops the
/// background loop first — two tasks sharing the PSRAM bus both slow down
/// when they collide, which would muddy the number.
int CmdPolicyBench(int argc, char **argv) {
    const int iters = (argc > 1) ? atoi(argv[1]) : 100;
    if (iters <= 0 || iters > 100000) {
        printf("usage: policy bench [1..100000]\n");
        return 1;
    }
    StopPolicyLoop();
    vTaskDelay(pdMS_TO_TICKS(50));
    float obs[duck::kMaxHidden] = {0};
    float act[duck::kMaxHidden];
    int64_t min_us = INT64_MAX, max_us = 0, sum = 0;
    static float ws[2 * duck::kMaxHidden];
    for (int i = 0; i < iters; ++i) {
        int64_t t0 = esp_timer_get_time();
        duck::Run(obs, act, ws);
        int64_t dt = esp_timer_get_time() - t0;
        min_us = dt < min_us ? dt : min_us;
        max_us = dt > max_us ? dt : max_us;
        sum += dt;
    }
    printf("%d forwards: avg %.2f ms, min %.2f ms, max %.2f ms\n", iters,
           sum / 1e3 / iters, min_us / 1e3, max_us / 1e3);
    return 0;
}

/// `policy loop [off]`: start/stop the 50 Hz-period inference task on core 1.
int CmdPolicyLoop(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "off") == 0) {
        StopPolicyLoop();
        printf("50 Hz loop stopping\n");
        return 0;
    }
    StartPolicyLoop();
    printf("50 Hz loop running on core 1 (policy stats for the window)\n");
    return 0;
}

/// `policy stats`: per-pass min/avg/max and 20 ms overruns since loop start.
int CmdPolicyStats(int, char **) {
    const int64_t ticks = g_loop.ticks.load();
    if (!g_loop.running.load() || ticks == 0) {
        printf("loop idle — 'policy loop' starts it\n");
        return 1;
    }
    printf("ticks %lld, misses(>20ms) %lld, per-pass min/avg/max %.2f/%.2f/%.2f ms\n",
           static_cast<long long>(ticks),
           static_cast<long long>(g_loop.misses.load()),
           g_loop.min_us.load() / 1e3,
           g_loop.sum_us.load() / 1e3 / ticks,
           g_loop.max_us.load() / 1e3);
    return 0;
}

/// `policy list`: every baked policy, marking the active one.
int CmdPolicyList(int, char **) {
    for (int i = 0; i < duck::kModelCount; ++i) {
        const duck::Model *m = duck::ModelAt(i);
        printf("%2d. %s%s\n", i, m->name,
               m == duck::CurrentModel() ? "   <-- active" : "");
    }
    return 0;
}

/// `policy use <name>`: runtime hot-swap. The candidate must first pass its
/// own golden gate — a quantization-regressed model is refused, the active one
/// keeps running.
int CmdPolicyUse(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: policy use <name>   ('policy list' shows the baked set)\n");
        return 1;
    }
    const duck::Model *m = duck::FindModel(argv[1]);
    if (!m) {
        printf("no policy named '%s' baked\n", argv[1]);
        return 1;
    }
    if (m == duck::CurrentModel()) {
        printf("'%s' is already active\n", m->name);
        return 0;
    }
    printf("gating '%s' before switch...\n", m->name);
    QMetrics wr, ws;
    double scale = 0.0;
    if (!GoldenSelfTest(*m, &wr, &ws, &scale)) {
        printf("'%s' failed its gate (cos %.6f, still maxabs %.4f) — switch refused\n",
               m->name, wr.cos, ws.max_abs);
        return 1;
    }
    duck::SetModel(m);
    printf("active policy: '%s'\n", m->name);
    return 0;
}

/// `imu`: live ICM-42688 readout — tilt the board and watch it move.
int CmdServo(int argc, char **argv) {
    const char *sub = (argc > 1) ? argv[1] : "stats";
    if (strcmp(sub, "off") == 0) {
        servo_bus_torque_enable(false);
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
        (void)f405_gateway_send_safe_stop();
#endif
        return 0;
    }
    if (strcmp(sub, "on") == 0) {
        servo_bus_torque_enable(true);
        return 0;
    }
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
    if (strcmp(sub, "f405") == 0) {
        printf("f405 ready=%d stale=%d tx=%" PRIu32 " rx_ok=%" PRIu32 " timeout=%" PRIu32 "\n",
               f405_gateway_ready() ? 1 : 0, f405_gateway_uplink_stale() ? 1 : 0,
               f405_gateway_tx_count(), f405_gateway_rx_ok(), f405_gateway_timeout_count());
        if (f405_gateway_has_status()) {
            f405_status_t st;
            f405_gateway_get_status(&st);
            printf("ts_ms=%" PRIu32 " range_mm=%u gyro=%.3f %.3f %.3f\n", st.ts_ms,
                   (unsigned)st.range_mm, (double)st.gx_rad_s, (double)st.gy_rad_s,
                   (double)st.gz_rad_s);
        }
        return 0;
    }
#endif
    servo_state_t st;
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE && CONFIG_MICRODUCK_F405_USE_IN_LOOP
    if (f405_gateway_ready() && f405_gateway_fill_servo_state(&st)) {
        printf("source f405, torque %s, reads ok=%" PRIu32 " fail=%" PRIu32 "\n",
               st.torque_enabled ? "ON" : "OFF", st.read_ok, st.read_fail);
    } else
#endif
    {
        servo_bus_get_state(&st);
        printf("torque %s, reads ok=%" PRIu32 " fail=%" PRIu32 "\n",
               st.torque_enabled ? "ON" : "OFF", st.read_ok, st.read_fail);
    }
    printf("joint pos_rel (15 phys, mouth@9):");
    for (int i = 0; i < MICRODUCK_NUM_JOINTS; ++i) {
        printf(" %+.2f", st.pos_rel[i]);
    }
    printf("\n");
    return 0;
}

int CmdServoDispatch(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: servo <stats|on|off"
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
               "|f405"
#endif
               ">\n");
        return 1;
    }
    return CmdServo(argc, argv);
}

int CmdImu(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "fast") == 0) {
        if (argc > 2 && strcmp(argv[2], "off") == 0) {
            imu::StopFastTask();
            printf("IMU 200 Hz task stopping\n");
            return 0;
        }
        if (!imu::StartFastTask()) {
            printf("IMU fast start failed (offline?)\n");
            return 1;
        }
        printf("IMU 200 Hz task running (SPI stand-in for imu_to_dxl@200)\n");
        return 0;
    }
    if (argc > 1 && strcmp(argv[1], "stats") == 0) {
        int64_t ticks = 0, misses = 0, mn = 0, mx = 0, sum = 0;
        imu::FastStats(&ticks, &misses, &mn, &mx, &sum);
        if (ticks == 0) {
            printf("IMU fast idle — 'imu fast' starts it\n");
            return 1;
        }
        printf("imu200 ticks %lld misses(>5ms) %lld min/avg/max %.2f/%.2f/%.2f ms running=%s\n",
               (long long)ticks, (long long)misses, mn / 1e3,
               sum / 1e3 / (double)ticks, mx / 1e3,
               imu::FastTaskRunning() ? "yes" : "no");
        return 0;
    }
    const float *a = imu::AccelG();
    const float *g = imu::GyroRad();
    const float *p = imu::ProjGravity();
    printf("accel g   : %+.3f %+.3f %+.3f\n", a[0], a[1], a[2]);
    printf("gyro rad/s: %+.3f %+.3f %+.3f\n", g[0], g[1], g[2]);
    printf("proj grav : %+.3f %+.3f %+.3f (upright = 0 0 -1)\n", p[0], p[1], p[2]);
    printf("fast200   : %s\n", imu::FastTaskRunning() ? "on" : "off");
    return 0;
}

int CmdReboot(int, char **) {
    fflush(stdout);
    esp_restart();
    return 0; // unreachable
}

/// `sound <list|tag|record [ms]|level [ms]>` — play cues or mic capture.
int CmdSound(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: sound <list|tag|record [ms]|level [ms]>\n");
        return 1;
    }
    if (strcmp(argv[1], "list") == 0) {
        int n = 0;
        const char *const *tags = sound_tags(&n);
        printf("tags (%d):", n);
        for (int i = 0; i < n; ++i) {
            printf(" %s%s", tags[i], sound_bank_has(tags[i]) ? "*" : "");
        }
        printf("\n(* = PCM bank from robotd/emotions WAV)\n");
        printf("available=%s play=%s mic=%s rate=%d Hz (ES8311+NS4150B)\n",
               sound_available() ? "yes" : "no", sound_hw_ready() ? "ready" : "log-only",
               sound_mic_ready() ? "ready" : "off", sound_sample_rate());
        return 0;
    }
    if (strcmp(argv[1], "record") == 0) {
        const int ms = (argc > 2) ? atoi(argv[2]) : 500;
        if (ms <= 0 || ms > 5000) {
            printf("record ms must be 1..5000\n");
            return 1;
        }
        if (!sound_mic_ready()) {
            printf("mic not ready\n");
            return 1;
        }
        const int n = (sound_sample_rate() * ms) / 1000;
        int16_t *buf = static_cast<int16_t *>(malloc(static_cast<size_t>(n) * sizeof(int16_t)));
        if (!buf) {
            printf("oom\n");
            return 1;
        }
        const int got = sound_record(buf, n, ms + 300);
        long long sum = 0;
        int peak = 0;
        for (int i = 0; i < got; ++i) {
            int v = buf[i];
            if (v < 0) {
                v = -v;
            }
            sum += v;
            if (v > peak) {
                peak = v;
            }
        }
        const int mean = got > 0 ? static_cast<int>(sum / got) : 0;
        printf("record %d/%d frames @ %d Hz, peak=%d mean_abs=%d\n", got, n, sound_sample_rate(), peak,
               mean);
        free(buf);
        return got > 0 ? 0 : 1;
    }
    if (strcmp(argv[1], "level") == 0) {
        const int ms = (argc > 2) ? atoi(argv[2]) : 100;
        const int peak = sound_mic_level(ms);
        if (peak < 0) {
            printf("mic level failed (mic off?)\n");
            return 1;
        }
        printf("mic peak=%d (window %d ms)\n", peak, ms);
        return 0;
    }
    if (!sound_play(argv[1])) {
        printf("sound play failed (init off?)\n");
        return 1;
    }
    return 0;
}

/// `tof <status|grab|inject <scene>|gate>` — distance frame + obstacle gate.
int CmdTof(int argc, char **argv) {
    const char *sub = (argc > 1) ? argv[1] : "status";
    if (strcmp(sub, "status") == 0) {
        tof_obstacle_t g{};
        tof_obstacle_update(&g);
        printf("backend=%s available=%s stop_m=%.2f react_m=%.2f\n", tof_backend_name(),
               tof_available() ? "yes" : "no", tof_stop_m(), tof_react_m());
        printf("gate ahead=%.2fm away=%+.0f age=%.2fs stop=%d slow=%d scale=%.2f\n", g.ahead_m,
               g.away, g.age_s, g.stop ? 1 : 0, g.slow ? 1 : 0, g.speed_scale);
        return 0;
    }
    if (strcmp(sub, "grab") == 0) {
        tof_frame_t fr{};
        if (!tof_grab(&fr)) {
            printf("tof grab failed\n");
            return 1;
        }
        uint32_t min_mm = 65535, max_mm = 0;
        for (int i = 0; i < TOF_ZONE_COUNT; ++i) {
            if (fr.status[i] == 0 && fr.dist_mm[i] > 0) {
                if (fr.dist_mm[i] < min_mm) {
                    min_mm = fr.dist_mm[i];
                }
                if (fr.dist_mm[i] > max_mm) {
                    max_mm = fr.dist_mm[i];
                }
            }
        }
        printf("frame seq=%" PRIu64 " ts_us=%" PRId64 " min_mm=%u max_mm=%u (8x8)\n", fr.seq,
               fr.ts_us, (unsigned)(min_mm == 65535 ? 0 : min_mm), (unsigned)max_mm);
        return 0;
    }
    if (strcmp(sub, "inject") == 0) {
        if (argc < 3) {
            printf("usage: tof inject <clear|near|wall|left|right|live>\n");
            return 1;
        }
        if (!tof_inject(argv[2])) {
            printf("inject failed\n");
            return 1;
        }
        char *args[] = {argv[0], const_cast<char *>("status")};
        return CmdTof(2, args);
    }
    if (strcmp(sub, "gate") == 0) {
        char *args[] = {argv[0], const_cast<char *>("status")};
        return CmdTof(2, args);
    }
    printf("usage: tof <status|grab|inject <scene>|gate>\n");
    return 1;
}

/// `voice <status|listen [off]|inject <intent>|test>` — ES8311 keyword intents.
int CmdVoice(int argc, char **argv) {
    const char *sub = (argc > 1) ? argv[1] : "status";
    if (strcmp(sub, "status") == 0) {
        printf("available=%s listening=%s last=%s mic=%s\n", voice_available() ? "yes" : "no",
               voice_listening() ? "yes" : "no", voice_intent_name(voice_last_intent()),
               sound_mic_ready() ? "ready" : "off");
        return 0;
    }
    if (strcmp(sub, "listen") == 0) {
        if (argc > 2 && strcmp(argv[2], "off") == 0) {
            voice_listen_stop();
            printf("voice listen off\n");
            return 0;
        }
        if (!voice_listen_start()) {
            printf("voice listen start failed\n");
            return 1;
        }
        printf("voice listen on (speak near mic; or voice inject <intent>)\n");
        return 0;
    }
    if (strcmp(sub, "inject") == 0) {
        if (argc < 3) {
            printf("usage: voice inject <stop|go|sit|stand|quack>\n");
            return 1;
        }
        if (!voice_inject(argv[2])) {
            printf("inject failed\n");
            return 1;
        }
        return 0;
    }
    if (strcmp(sub, "test") == 0) {
        /* Synth each template through the matcher — no mic needed. */
        const int sr = 16000;
        const int n = sr / 2;
        int16_t *buf = static_cast<int16_t *>(malloc(static_cast<size_t>(n) * sizeof(int16_t)));
        if (!buf) {
            printf("oom\n");
            return 1;
        }
        int fails = 0;
        const voice_match_id_t ids[] = {VOICE_MATCH_STOP, VOICE_MATCH_GO, VOICE_MATCH_SIT,
                                        VOICE_MATCH_STAND, VOICE_MATCH_QUACK};
        for (voice_match_id_t id : ids) {
            voice_synth_utterance(id, buf, n, sr);
            float feat[VOICE_FEAT_DIM];
            float score = 0.f;
            if (!voice_extract_feat(buf, n, feat)) {
                printf("%s: extract FAIL\n", voice_match_name(id));
                ++fails;
                continue;
            }
            const voice_match_id_t got = voice_match_feat(feat, &score);
            const bool ok = got == id;
            printf("%s: match=%s score=%.3f %s\n", voice_match_name(id), voice_match_name(got),
                   score, ok ? "OK" : "FAIL");
            if (!ok) {
                ++fails;
            }
        }
        free(buf);
        return fails == 0 ? 0 : 1;
    }
    printf("usage: voice <status|listen [off]|inject <intent>|test>\n");
    return 1;
}

/// `vision <status|grab|detect>`: frame-bus bring-up (synthetic until CSI wired).
int CmdVision(int argc, char **argv) {
    const char *sub = (argc > 1) ? argv[1] : "status";
    if (strcmp(sub, "status") == 0) {
        printf("backend=%s available=%s mean_luma=%d\n", vision_backend_name(),
               vision_available() ? "yes" : "no", vision_mean_luma());
        return 0;
    }
    if (strcmp(sub, "grab") == 0) {
        vision_frame_t fr;
        if (!vision_grab(&fr)) {
            printf("vision grab failed\n");
            return 1;
        }
        printf("frame seq=%" PRIu64 " %ux%u stride=%u ts_us=%" PRId64 " mean=%d\n", fr.seq,
               (unsigned)fr.width, (unsigned)fr.height, (unsigned)fr.stride, fr.ts_us,
               vision_mean_luma());
        vision_release();
        return 0;
    }
    if (strcmp(sub, "detect") == 0) {
        vision_detect_t ball{}, pet{};
        (void)vision_detect_ball(&ball);
        (void)vision_detect_pet(&pet);
        printf("ball present=%d  pet present=%d  (YOLO/duck-detect not on P4)\n",
               ball.present ? 1 : 0, pet.present ? 1 : 0);
        return 0;
    }
    printf("usage: vision <status|grab|detect>\n");
    return 1;
}

// esp_console command names are single tokens: one "policy" command
// dispatches on the subcommand ("policy test", "policy bench 100", ...).
// Usage: policy <list|use|test|bench [n]|loop [off]|stats>
int CmdPolicy(int argc, char **argv) {
    const char *sub = (argc > 1) ? argv[1] : "";
    if (strcmp(sub, "test") == 0) return CmdPolicyTest(0, nullptr);
    if (strcmp(sub, "bench") == 0) return CmdPolicyBench(argc - 1, argv + 1);
    if (strcmp(sub, "loop") == 0) return CmdPolicyLoop(argc - 1, argv + 1);
    if (strcmp(sub, "stats") == 0) return CmdPolicyStats(0, nullptr);
    if (strcmp(sub, "list") == 0) return CmdPolicyList(0, nullptr);
    if (strcmp(sub, "use") == 0) return CmdPolicyUse(argc - 1, argv + 1);
    printf("usage: policy <list|use <name>|test|bench [n]|loop [off]|stats>\n");
    return 1;
}

int CmdSkill(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: skill <status|walk|stand|sit|rise|ground_pick|kick|kick_right|roulade|roller>\n");
        return 1;
    }
    if (strcmp(argv[1], "status") == 0) {
        printf("driving=%s sit=%d limp=%s fallen=%s\n", skills_driving_label(),
               (int)skills_sit_state(), g_limp.load() ? "yes" : "no",
               safety_fallen(&g_safety) ? "yes" : "no");
        return 0;
    }
    if (!skills_force(argv[1])) {
        printf("unknown skill mode '%s'\n", argv[1]);
        return 1;
    }
    printf("skill -> %s (driving=%s)\n", argv[1], skills_driving_label());
    return 0;
}

int CmdEmotion(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: emotion <list|play <name>|stop|status>\n");
        return 1;
    }
    if (strcmp(argv[1], "list") == 0) {
        size_t n = 0;
        const emotion_clip_t *c = emotion_clips(&n);
        printf("emotions (%u):", (unsigned)n);
        for (size_t i = 0; i < n; ++i) {
            printf(" %s", c[i].name);
        }
        printf("\n");
        return 0;
    }
    if (strcmp(argv[1], "stop") == 0) {
        emotion_stop();
        return 0;
    }
    if (strcmp(argv[1], "status") == 0) {
        printf("emotion active=%s name=%s\n", emotion_active() ? "yes" : "no",
               emotion_current_name() ? emotion_current_name() : "-");
        return 0;
    }
    if (strcmp(argv[1], "play") == 0) {
        if (argc < 3) {
            printf("usage: emotion play <name>\n");
            return 1;
        }
        if (!emotion_play(argv[2])) {
            printf("unknown emotion '%s'\n", argv[2]);
            return 1;
        }
        (void)sound_play(argv[2]);
        return 0;
    }
    printf("usage: emotion <list|play <name>|stop|status>\n");
    return 1;
}

int CmdTheremin(int argc, char **argv) {
    if (argc < 2) {
        printf("usage: theremin <up|down|status|beep>\n");
        return 1;
    }
    if (strcmp(argv[1], "up") == 0) {
        theremin_set_active(true);
        printf("theremin up\n");
        return 0;
    }
    if (strcmp(argv[1], "down") == 0) {
        theremin_set_active(false);
        printf("theremin down\n");
        return 0;
    }
    if (strcmp(argv[1], "beep") == 0) {
        tof_obstacle_t gate{};
        tof_obstacle_update(&gate);
        theremin_set_active(true);
        theremin_note_t n = theremin_from_ahead_m(gate.ahead_m);
        if (n.note_hz <= 0.f) {
            n.note_hz = 440.f;
        }
        (void)theremin_beep(n.note_hz, 200);
        printf("beep %.0f Hz closeness=%.2f ahead=%.2f m\n", (double)n.note_hz,
               (double)n.closeness, (double)gate.ahead_m);
        return 0;
    }
    if (strcmp(argv[1], "status") == 0) {
        tof_obstacle_t gate{};
        tof_obstacle_update(&gate);
        theremin_note_t n = theremin_from_ahead_m(gate.ahead_m);
        printf("active=%s ahead=%.2f m closeness=%.2f hz=%.0f mouth=%.2f\n",
               theremin_active() ? "yes" : "no", (double)gate.ahead_m, (double)n.closeness,
               (double)n.note_hz, (double)n.mouth);
        return 0;
    }
    printf("usage: theremin <up|down|status|beep>\n");
    return 1;
}

int CmdPosture(int, char **) {
    float grav[3];
    imu::Snapshot(nullptr, grav);
    if (!imu::FastTaskRunning()) {
        const float *p = imu::ProjGravity();
        grav[0] = p[0];
        grav[1] = p[1];
        grav[2] = p[2];
    }
    servo_state_t st{};
    servo_bus_get_state(&st);
    posture_reading_t r = posture_classify(grav, st.pos_rel);
    printf("posture=%s tilt=%.1f deg gravity_z=%+.3f\n", posture_name(r.posture),
           (double)r.tilt_deg, (double)r.gravity_z);
    return 0;
}

int CmdValidate(int, char **) {
    const int64_t ticks = g_loop_val.ticks;
    if (ticks == 0) {
        printf("no loop samples — start with 'policy loop'\n");
        return 1;
    }
    const double avg = loop_validate_avg_us(&g_loop_val);
    const bool ok = loop_validate_ok(&g_loop_val, 0.25, 0.05);
    printf("50 Hz validate: ticks %lld overruns %lld min/avg/max %.2f/%.2f/%.2f ms — %s\n",
           (long long)ticks, (long long)g_loop_val.overruns, g_loop_val.min_us / 1e3, avg / 1e3,
           g_loop_val.max_us / 1e3, ok ? "OK" : "CHECK");
    return ok ? 0 : 1;
}

void OnVoiceIntent(voice_intent_t intent, void *) {
    microduck_command_block_t cmd = MICRODUCK_COMMAND_IDLE;
    uint32_t seq = 0;
    cmd_bus_get(&cmd, &seq);
    switch (intent) {
    case VOICE_INTENT_STOP:
        cmd.twist[0] = 0.f;
        cmd.twist[1] = 0.f;
        cmd.twist[2] = 0.f;
        cmd_bus_set(&cmd, seq + 1);
        (void)sound_play("no");
        break;
    case VOICE_INTENT_GO: {
#if defined(CONFIG_MICRODUCK_VOICE_GO_VX)
        const float vx = CONFIG_MICRODUCK_VOICE_GO_VX / 1000.0f;
#else
        const float vx = 0.25f;
#endif
        cmd.twist[0] = vx;
        cmd.twist[1] = 0.f;
        cmd.twist[2] = 0.f;
        cmd_bus_set(&cmd, seq + 1);
        (void)sound_play("yes");
        break;
    }
    case VOICE_INTENT_SIT:
        (void)skills_force("sit");
        (void)emotion_play("curious");
        (void)sound_play("curious");
        break;
    case VOICE_INTENT_STAND:
        if (skills_sit_state() == SKILL_SIT_SITTING) {
            (void)skills_force("rise");
        } else {
            (void)skills_force("stand");
        }
        (void)sound_play("yes");
        break;
    case VOICE_INTENT_QUACK:
        (void)emotion_play("yes");
        (void)sound_play("hello");
        break;
    default:
        break;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// Startup banner
// ---------------------------------------------------------------------------
static constexpr const char *kBanner =
    "\033[2J\033[H"
    "\r\n"
    "\033[1;33m"
    "      _\r\n"
    "     / \\   microduck_esp32 \r\n"
    "     \\_C\\   microduck policies, INT8, on ESP32-P4\r\n"
    "      /  \\_.\r\n"
    "     '----'\r\n"
    "\033[0m\r\n";

extern "C" void app_main(void) {
    printf("%s", kBanner);
    ESP_LOGI(kTag, "microduck_esp32 starting");

    // Fail fast if the board lacks the one thing a fast pass needs.
    const size_t psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    if (psram == 0) {
        ESP_LOGW(kTag, "no PSRAM found — weights will stream from flash, expect ~3x slower");
    }

    cmd_bus_init();
    cmd_link_start();

    if (imu::Init()) {
        ESP_LOGI(kTag, "IMU online — loop observations carry real gyro + gravity");
    } else {
        ESP_LOGW(kTag, "IMU offline — loop observations stay synthetic");
    }

#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
    if (f405_gateway_init()) {
        f405_gateway_set_timeout_hook(OnF405UplinkTimeout, nullptr);
        ESP_LOGI(kTag, "F405 UART gateway online — S288/IMU/range via F405");
    } else {
        ESP_LOGW(kTag, "F405 UART gateway init failed");
    }
#endif

    if (servo_bus_init()) {
        ESP_LOGI(kTag, "servo bus online — closed-loop 50 Hz control");
    } else {
        ESP_LOGW(kTag, "servo bus offline — proprioception and actuation disabled");
    }

    if (sound_init()) {
        ESP_LOGI(kTag, "sound cues ready (PCM bank + synth fallback)");
    } else {
        ESP_LOGW(kTag, "sound offline");
    }

    (void)emotion_init();
    (void)skills_init();
    fall_predictor_init(&g_fall, nullptr);
    safety_init(&g_safety, nullptr);
    (void)theremin_init();

    if (vision_init()) {
        ESP_LOGI(kTag, "vision frame bus ready backend=%s", vision_backend_name());
    } else {
        ESP_LOGW(kTag, "vision offline");
    }

    if (tof_init()) {
        ESP_LOGI(kTag, "tof frame bus ready backend=%s", tof_backend_name());
    } else {
        ESP_LOGW(kTag, "tof offline");
    }

    if (voice_init()) {
        voice_set_callback(OnVoiceIntent, nullptr);
        ESP_LOGI(kTag, "voice control ready (VAD+templates; no Whisper ASR)");
#if CONFIG_MICRODUCK_VOICE_AUTOSTART
        if (voice_listen_start()) {
            ESP_LOGI(kTag, "voice listen autostart");
        }
#endif
    } else {
        ESP_LOGW(kTag, "voice control offline");
    }

    if (imu::StartFastTask()) {
        ESP_LOGI(kTag, "IMU @200 Hz fast task started");
    }

    QMetrics wr, ws;
    double scale = 0.0;
    const bool pass = GoldenSelfTest(*duck::CurrentModel(), &wr, &ws, &scale);
    ESP_LOGI(kTag, "INT8 self-test of '%s': random cos %.6f/relL2 %.5f, "
             "standing maxabs %.4f (scale %.2f) — %s",
             duck::CurrentModel()->name, wr.cos, wr.rel_l2, ws.max_abs, scale,
             pass ? "PASS" : "FAIL");

    StartPolicyLoop();

    shell::Shell::Config shell_cfg;
    shell_cfg.prompt          = "microduck> ";
    shell_cfg.welcome_message = "microduck_esp32 ready. 'help' for commands.\r\n";
    // 6 KiB overflowed when the watchdog backtrace printer ran inside the REPL
    // task; the bench prints and panic dumps need the headroom.
    shell_cfg.task_stack_size = 10240;
    shell_cfg.task_priority   = 2;
    shell_cfg.max_history_len = 20;

    static shell::Shell g_shell(shell_cfg);
    g_shell.RegisterCommand({"info",   "Chip, PSRAM, weight placement, active policy",
                            "",        CmdInfo});
    g_shell.RegisterCommand({"policy", "List/use baked policies; gate, bench, loop",
                            "<list|use <name>|test|bench [n]|loop [off]|stats>",
                            CmdPolicy});
    g_shell.RegisterCommand({"imu", "ICM-42688 SPI; optional 200 Hz fast task",
                            "[fast [off]|stats]", CmdImu});
    g_shell.RegisterCommand({"servo",  "Servo bus (Feetech/S288"
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
                                                       "/F405"
#endif
                                                       "): stats, torque"
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
                                                       ", f405"
#endif
                            ,
                            "<stats|on|off"
#if CONFIG_MICRODUCK_F405_GATEWAY_ENABLE
                            "|f405"
#endif
                            ">", CmdServoDispatch});
    g_shell.RegisterCommand({"sound",  "ES8311 play tags / PCM bank; mic record/level",
                            "<list|tag|record [ms]|level [ms]>", CmdSound});
    g_shell.RegisterCommand({"vision", "Frame bus: status, synthetic grab, detect stub",
                            "<status|grab|detect>", CmdVision});
    g_shell.RegisterCommand({"tof", "ToF 8x8 + obstacle gate (tofd/autod-style)",
                            "<status|grab|inject <scene>|gate>", CmdTof});
    g_shell.RegisterCommand({"voice", "Mic keyword intents (or inject)",
                            "<status|listen [off]|inject <intent>|test>", CmdVoice});
    g_shell.RegisterCommand({"skill", "robotd-like net scheduler",
                            "<status|walk|stand|sit|rise|ground_pick|kick|kick_right|roulade|roller>",
                            CmdSkill});
    g_shell.RegisterCommand({"emotion", "robotd emotion JSON keyframes + sound",
                            "<list|play <name>|stop|status>", CmdEmotion});
    g_shell.RegisterCommand({"theremin", "ToF closeness → tone (robotd theremin)",
                            "<up|down|status|beep>", CmdTheremin});
    g_shell.RegisterCommand({"posture", "Tilt/fold posture classify",
                            "", CmdPosture});
    g_shell.RegisterCommand({"validate", "50 Hz loop overrun helper",
                            "", CmdValidate});
    g_shell.Start();
}
