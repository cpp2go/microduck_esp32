// Host-side F405 gateway frame codec checks (no hardware / no ESP-IDF).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

extern "C" {
#include "f405_proto.h"
}

static int fails;

static void expect(bool ok, const char *msg)
{
    if (!ok) {
        std::printf("FAIL %s\n", msg);
        ++fails;
    }
}

int main()
{
    fails = 0;

    // CRC: empty → init value
    expect(f405_crc16_ccitt(nullptr, 0) == 0xFFFFu, "crc empty");

    // Known vector: bytes {0x01, 0x02} with init 0xFFFF poly 0x1021 MSB-first
    const uint8_t sample[] = {0x01, 0x02};
    const uint16_t crc_sample = f405_crc16_ccitt(sample, sizeof(sample));
    // Independently recomputed reference:
    uint16_t ref = 0xFFFF;
    for (uint8_t b : sample) {
        ref ^= static_cast<uint16_t>(b) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            ref = (ref & 0x8000u) ? static_cast<uint16_t>((ref << 1) ^ 0x1021u)
                                  : static_cast<uint16_t>(ref << 1);
        }
    }
    expect(crc_sample == ref, "crc sample matches bit loop");

    f405_joint_cmd_t cmds[F405_NUM_JOINTS] = {};
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        cmds[i].pos_rad = 0.001f * static_cast<float>(i);
        cmds[i].kp = 10.0f;
        cmds[i].kd = 1.0f;
        cmds[i].tor_nm = -0.05f;
    }
    uint8_t down[F405_DOWN_FRAME_LEN];
    expect(f405_pack_joint_target(7, cmds, down) == F405_DOWN_FRAME_LEN, "pack down size");
    expect(down[0] == F405_MAGIC0 && down[1] == F405_MAGIC1, "down magic");
    expect(down[4] == 7 && down[5] == F405_CMD_JOINT_TARGET, "down seq/cmd");
    const uint16_t len_field = static_cast<uint16_t>(down[2] | (down[3] << 8));
    expect(len_field == F405_DOWN_LEN_FIELD, "down len field");
    const uint16_t crc_wire =
        static_cast<uint16_t>(down[F405_DOWN_FRAME_LEN - 2] | (down[F405_DOWN_FRAME_LEN - 1] << 8));
    expect(crc_wire == f405_crc16_ccitt(down + 2, 2u + F405_DOWN_LEN_FIELD), "down crc");

    // Joint 0 quantize: pos 0 → 0, kp 10.0 → 1000
    expect(down[6] == 0 && down[7] == 0, "joint0 pos");
    const uint16_t kp0 = static_cast<uint16_t>(down[8] | (down[9] << 8));
    expect(kp0 == 1000, "joint0 kp×100");

    // Status pack → RX state machine → unpack round-trip
    f405_status_t st{};
    st.ts_ms = 123456u;
    st.ax_mps2 = 0.1f;
    st.ay_mps2 = -0.2f;
    st.az_mps2 = 9.81f;
    st.gx_rad_s = 0.01f;
    st.gy_rad_s = -0.02f;
    st.gz_rad_s = 0.03f;
    st.range_mm = 420;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        st.joints[i].pos_rad = 0.01f * static_cast<float>(i);
        st.joints[i].vel_rad_s = -0.001f * static_cast<float>(i);
        st.joints[i].tor_nm = 0.002f * static_cast<float>(i);
        st.joints[i].temp_c = static_cast<int8_t>(30 + i);
        st.joints[i].flags = static_cast<uint8_t>(i & 3);
    }
    uint8_t up[F405_UP_FRAME_LEN];
    expect(f405_pack_status_for_test(9, &st, up), "pack status");
    expect(up[5] == F405_CMD_STATUS, "up cmd");

    f405_rx_reset();
    bool got = false;
    uint8_t cmd = 0, seq = 0;
    const uint8_t *payload = nullptr;
    size_t plen = 0;
    for (size_t i = 0; i < F405_UP_FRAME_LEN; ++i) {
        if (f405_rx_feed(up[i], &cmd, &payload, &plen, &seq)) {
            got = true;
            break;
        }
    }
    expect(got, "rx assembled frame");
    expect(seq == 9 && cmd == F405_CMD_STATUS, "rx seq/cmd");
    expect(plen == F405_UP_PAYLOAD_LEN, "rx payload len");

    f405_status_t back{};
    expect(f405_unpack_status(payload, plen, &back), "unpack status");
    expect(back.ts_ms == 123456u, "ts");
    expect(back.range_mm == 420, "range");
    expect(std::fabs(back.az_mps2 - 9.81f) < 0.002f, "az");
    expect(std::fabs(back.gz_rad_s - 0.03f) < 0.002f, "gz");
    expect(std::fabs(back.joints[3].pos_rad - 0.03f) < 0.002f, "j3 pos");
    expect(back.joints[3].temp_c == 33, "j3 temp");
    expect(back.joints[3].flags == 3, "j3 flags");

    // Corrupt CRC must not accept
    uint8_t bad[F405_UP_FRAME_LEN];
    std::memcpy(bad, up, sizeof(bad));
    bad[F405_UP_FRAME_LEN - 1] ^= 0xFFu;
    f405_rx_reset();
    got = false;
    for (size_t i = 0; i < F405_UP_FRAME_LEN; ++i) {
        if (f405_rx_feed(bad[i], &cmd, &payload, &plen, &seq)) {
            got = true;
        }
    }
    expect(!got, "reject bad crc");

    // Noise before magic still finds frame
    f405_rx_reset();
    const uint8_t noise[] = {0x00, 0x11, 0xAA, 0x00};
    for (uint8_t b : noise) {
        (void)f405_rx_feed(b, &cmd, &payload, &plen, &seq);
    }
    got = false;
    for (size_t i = 0; i < F405_UP_FRAME_LEN; ++i) {
        if (f405_rx_feed(up[i], &cmd, &payload, &plen, &seq)) {
            got = true;
            break;
        }
    }
    expect(got && cmd == F405_CMD_STATUS, "resync after noise");

    if (fails) {
        std::printf("f405_proto: %d FAIL\n", fails);
        return 2;
    }
    std::printf("f405_proto: PASS (CRC + pack/unpack + RX FSM)\n");
    return 0;
}
