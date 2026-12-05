// SPDX-License-Identifier: MIT
#include "s288_codec.h"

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

int main(void)
{
    uint8_t pkt[S288_CMD_LEN];
    s288_build_control(0, S288_MODE_FOC, true, 0.0f, 0.0f, 0.0f, 10.0f, 0.5f, pkt);
    expect(pkt[0] == 0xFE && pkt[1] == 0xEE, "cmd header");
    expect((pkt[2] & 0x0F) == 0, "id 0");
    expect(((pkt[2] >> 4) & 0x07) == S288_MODE_FOC, "mode foc");

    /* 伪造最小合法反馈：头 + mode + 零载荷 + CRC */
    uint8_t fbk[S288_FBK_LEN];
    memset(fbk, 0, sizeof(fbk));
    fbk[0] = 0xFC;
    fbk[1] = 0xEE;
    fbk[2] = 0x10; /* id0 mode1 */
    const uint32_t crc = s288_crc32(fbk + 2, 20);
    fbk[22] = (uint8_t)(crc & 0xFF);
    fbk[23] = (uint8_t)((crc >> 8) & 0xFF);
    fbk[24] = (uint8_t)((crc >> 16) & 0xFF);
    fbk[25] = (uint8_t)((crc >> 24) & 0xFF);

    s288_feedback_t out;
    expect(s288_parse_feedback(fbk, &out), "parse fbk");
    expect(out.id == 0 && out.mode == S288_MODE_FOC, "fbk id/mode");
    expect(fabsf(out.output_pos) < 1e-4f, "pos ~0");

    if (g_fail) {
        fprintf(stderr, "s288_codec_test: %d failures\n", g_fail);
        return 1;
    }
    printf("s288_codec_test: PASS\n");
    return 0;
}
