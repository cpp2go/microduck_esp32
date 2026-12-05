// SPDX-License-Identifier: MIT
#include "f405_proto.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail;

static void expect(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        g_fail++;
    }
}

static void test_crc_known(void)
{
    const uint8_t d[] = {0x00, 0x02, 0x01, 0x81};
    const uint16_t c = f405_crc16_ccitt(d, sizeof(d));
    expect(c != 0, "crc non-zero");
    expect(f405_crc16_ccitt(d, sizeof(d)) == c, "crc stable");
}

static void test_pack_unpack_roundtrip(void)
{
    f405_status_t st;
    memset(&st, 0, sizeof(st));
    st.ts_ms = 12345;
    st.ax_mps2 = 0.1f;
    st.ay_mps2 = -0.2f;
    st.az_mps2 = 9.81f;
    st.gx_rad_s = 0.01f;
    st.gy_rad_s = -0.02f;
    st.gz_rad_s = 0.03f;
    st.range_mm = 250;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        st.joints[i].pos_rad = F405_DEFAULT_POSITION[i];
        st.joints[i].vel_rad_s = 0.1f * (float)i;
        st.joints[i].tor_nm = 0.01f;
        st.joints[i].temp_c = 30;
        st.joints[i].flags = 0;
    }

    uint8_t frame[F405_UP_FRAME_LEN];
    expect(f405_pack_status(7, &st, frame) == F405_UP_FRAME_LEN, "pack status len");
    expect(frame[0] == F405_MAGIC0 && frame[1] == F405_MAGIC1, "magic");
    expect(frame[5] == F405_CMD_STATUS, "cmd 0x81");

    f405_rx_reset();
    uint8_t cmd = 0, seq = 0;
    const uint8_t *payload = NULL;
    size_t plen = 0;
    bool got = false;
    for (size_t i = 0; i < F405_UP_FRAME_LEN; ++i) {
        if (f405_rx_feed(frame[i], &cmd, &payload, &plen, &seq)) {
            got = true;
            break;
        }
    }
    expect(got, "rx parse status");
    expect(cmd == F405_CMD_STATUS, "rx cmd");
    expect(seq == 7, "rx seq");
    expect(plen == F405_UP_PAYLOAD_LEN, "rx payload len");
}

static void test_downlink_unpack(void)
{
    /* 手工组一帧下行，经 rx_feed 再 unpack */
    uint8_t frame[F405_DOWN_FRAME_LEN];
    memset(frame, 0, sizeof(frame));
    frame[0] = F405_MAGIC0;
    frame[1] = F405_MAGIC1;
    frame[2] = (uint8_t)(F405_DOWN_LEN_FIELD & 0xFF);
    frame[3] = (uint8_t)((F405_DOWN_LEN_FIELD >> 8) & 0xFF);
    frame[4] = 3;
    frame[5] = F405_CMD_JOINT_TARGET;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        uint8_t *p = frame + 6 + i * 8;
        const int16_t pos = (int16_t)lroundf(F405_DEFAULT_POSITION[i] * 1000.0f);
        const uint16_t kp = 1000; /* 10.00 */
        const uint16_t kd = 50;   /* 0.50 */
        p[0] = (uint8_t)(pos & 0xFF);
        p[1] = (uint8_t)((pos >> 8) & 0xFF);
        p[2] = (uint8_t)(kp & 0xFF);
        p[3] = (uint8_t)((kp >> 8) & 0xFF);
        p[4] = (uint8_t)(kd & 0xFF);
        p[5] = (uint8_t)((kd >> 8) & 0xFF);
        p[6] = 0;
        p[7] = 0;
    }
    const uint16_t crc = f405_crc16_ccitt(frame + 2, 2u + F405_DOWN_LEN_FIELD);
    frame[4 + F405_DOWN_LEN_FIELD] = (uint8_t)(crc & 0xFF);
    frame[5 + F405_DOWN_LEN_FIELD] = (uint8_t)((crc >> 8) & 0xFF);

    f405_rx_reset();
    uint8_t cmd = 0, seq = 0;
    const uint8_t *payload = NULL;
    size_t plen = 0;
    bool got = false;
    for (size_t i = 0; i < F405_DOWN_FRAME_LEN; ++i) {
        if (f405_rx_feed(frame[i], &cmd, &payload, &plen, &seq)) {
            got = true;
        }
    }
    expect(got, "rx downlink");
    f405_joint_cmd_t cmds[F405_NUM_JOINTS];
    expect(f405_unpack_joint_target(payload, plen, cmds), "unpack joints");
    expect(fabsf(cmds[1].pos_rad - F405_DEFAULT_POSITION[1]) < 0.002f, "pos slot1");
    expect(fabsf(cmds[0].kp - 10.0f) < 0.01f, "kp");
    expect(fabsf(cmds[0].kd - 0.5f) < 0.01f, "kd");
}

int main(void)
{
    test_crc_known();
    test_pack_unpack_roundtrip();
    test_downlink_unpack();
    if (g_fail) {
        fprintf(stderr, "f405_proto_test: %d failures\n", g_fail);
        return 1;
    }
    printf("f405_proto_test: PASS\n");
    return 0;
}
