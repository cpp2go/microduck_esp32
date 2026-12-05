// SPDX-License-Identifier: MIT

#include "f405_proto.h"

#include <string.h>

uint16_t f405_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static void put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static void put_i16_le(uint8_t *p, int16_t v)
{
    put_u16_le(p, (uint16_t)v);
}

static void put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint16_t get_u16_le(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static int16_t get_i16_le(const uint8_t *p)
{
    return (int16_t)get_u16_le(p);
}

static uint32_t get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t quantize_i16(float v, float scale)
{
    const float q = v * scale;
    if (q > 32767.0f) {
        return 32767;
    }
    if (q < -32768.0f) {
        return -32768;
    }
    return (int16_t)(q >= 0.0f ? q + 0.5f : q - 0.5f);
}

static uint16_t quantize_u16(float v, float scale)
{
    const float q = v * scale;
    if (q > 65535.0f) {
        return 65535u;
    }
    if (q < 0.0f) {
        return 0;
    }
    return (uint16_t)(q + 0.5f);
}

size_t f405_pack_joint_target(uint8_t seq, const f405_joint_cmd_t cmds[F405_NUM_JOINTS],
                              uint8_t out[F405_DOWN_FRAME_LEN])
{
    if (!cmds || !out) {
        return 0;
    }
    out[0] = F405_MAGIC0;
    out[1] = F405_MAGIC1;
    put_u16_le(out + 2, (uint16_t)F405_DOWN_LEN_FIELD);
    out[4] = seq;
    out[5] = F405_CMD_JOINT_TARGET;
    uint8_t *p = out + 6;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        put_i16_le(p + 0, quantize_i16(cmds[i].pos_rad, 1000.0f));
        put_u16_le(p + 2, quantize_u16(cmds[i].kp, 100.0f));
        put_u16_le(p + 4, quantize_u16(cmds[i].kd, 100.0f));
        put_i16_le(p + 6, quantize_i16(cmds[i].tor_nm, 1000.0f));
        p += F405_JOINT_BYTES;
    }
    /* CRC over len..payload end (skip magic). */
    const uint16_t crc = f405_crc16_ccitt(out + 2, 2u + F405_DOWN_LEN_FIELD);
    put_u16_le(out + 4 + F405_DOWN_LEN_FIELD, crc);
    return F405_DOWN_FRAME_LEN;
}

/* -------- RX state machine -------- */

enum {
    RX_HUNT0 = 0,
    RX_HUNT1,
    RX_LEN0,
    RX_LEN1,
    RX_BODY,
};

static uint8_t s_rx_state;
static uint16_t s_rx_len;
static uint16_t s_rx_need; /* body bytes after len field (= len + 2 crc) */
static uint16_t s_rx_got;
static uint8_t s_rx_buf[2 + 2 + 256 + 2]; /* magic + len + body+crc (len capped) */

void f405_rx_reset(void)
{
    s_rx_state = RX_HUNT0;
    s_rx_len = 0;
    s_rx_need = 0;
    s_rx_got = 0;
}

bool f405_rx_feed(uint8_t byte, uint8_t *cmd_out, const uint8_t **payload_out, size_t *payload_len_out,
                  uint8_t *seq_out)
{
    if (!cmd_out || !payload_out || !payload_len_out || !seq_out) {
        return false;
    }
    switch (s_rx_state) {
    case RX_HUNT0:
        if (byte == F405_MAGIC0) {
            s_rx_buf[0] = byte;
            s_rx_state = RX_HUNT1;
        }
        break;
    case RX_HUNT1:
        if (byte == F405_MAGIC1) {
            s_rx_buf[1] = byte;
            s_rx_state = RX_LEN0;
        } else if (byte == F405_MAGIC0) {
            s_rx_buf[0] = byte;
            /* stay HUNT1 */
        } else {
            s_rx_state = RX_HUNT0;
        }
        break;
    case RX_LEN0:
        s_rx_buf[2] = byte;
        s_rx_state = RX_LEN1;
        break;
    case RX_LEN1:
        s_rx_buf[3] = byte;
        s_rx_len = get_u16_le(s_rx_buf + 2);
        if (s_rx_len < 2 || s_rx_len > 256) {
            f405_rx_reset();
            break;
        }
        s_rx_need = (uint16_t)(s_rx_len + 2u); /* body + crc */
        s_rx_got = 0;
        s_rx_state = RX_BODY;
        break;
    case RX_BODY:
        s_rx_buf[4 + s_rx_got] = byte;
        s_rx_got++;
        if (s_rx_got < s_rx_need) {
            break;
        }
        {
            const uint16_t crc_got = get_u16_le(s_rx_buf + 4 + s_rx_len);
            const uint16_t crc_exp = f405_crc16_ccitt(s_rx_buf + 2, 2u + s_rx_len);
            if (crc_got != crc_exp) {
                f405_rx_reset();
                break;
            }
            *seq_out = s_rx_buf[4];
            *cmd_out = s_rx_buf[5];
            *payload_out = s_rx_buf + 6;
            *payload_len_out = (size_t)s_rx_len - 2u;
            f405_rx_reset();
            return true;
        }
    default:
        f405_rx_reset();
        break;
    }
    return false;
}

bool f405_unpack_status(const uint8_t *payload, size_t payload_len, f405_status_t *out)
{
    if (!payload || !out || payload_len != F405_UP_PAYLOAD_LEN) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->ts_ms = get_u32_le(payload + 0);
    out->ax_mps2 = (float)get_i16_le(payload + 4) / 1000.0f;
    out->ay_mps2 = (float)get_i16_le(payload + 6) / 1000.0f;
    out->az_mps2 = (float)get_i16_le(payload + 8) / 1000.0f;
    out->gx_rad_s = (float)get_i16_le(payload + 10) / 1000.0f;
    out->gy_rad_s = (float)get_i16_le(payload + 12) / 1000.0f;
    out->gz_rad_s = (float)get_i16_le(payload + 14) / 1000.0f;
    out->range_mm = get_u16_le(payload + 16);
    const uint8_t *jp = payload + 18;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        out->joints[i].pos_rad = (float)get_i16_le(jp + 0) / 1000.0f;
        out->joints[i].vel_rad_s = (float)get_i16_le(jp + 2) / 1000.0f;
        out->joints[i].tor_nm = (float)get_i16_le(jp + 4) / 1000.0f;
        out->joints[i].temp_c = (int8_t)jp[6];
        out->joints[i].flags = jp[7];
        jp += F405_JOINT_BYTES;
    }
    return true;
}

bool f405_pack_status_for_test(uint8_t seq, const f405_status_t *st, uint8_t out[F405_UP_FRAME_LEN])
{
    if (!st || !out) {
        return false;
    }
    out[0] = F405_MAGIC0;
    out[1] = F405_MAGIC1;
    put_u16_le(out + 2, (uint16_t)F405_UP_LEN_FIELD);
    out[4] = seq;
    out[5] = F405_CMD_STATUS;
    uint8_t *p = out + 6;
    put_u32_le(p + 0, st->ts_ms);
    put_i16_le(p + 4, quantize_i16(st->ax_mps2, 1000.0f));
    put_i16_le(p + 6, quantize_i16(st->ay_mps2, 1000.0f));
    put_i16_le(p + 8, quantize_i16(st->az_mps2, 1000.0f));
    put_i16_le(p + 10, quantize_i16(st->gx_rad_s, 1000.0f));
    put_i16_le(p + 12, quantize_i16(st->gy_rad_s, 1000.0f));
    put_i16_le(p + 14, quantize_i16(st->gz_rad_s, 1000.0f));
    put_u16_le(p + 16, st->range_mm);
    p += 18;
    for (int i = 0; i < F405_NUM_JOINTS; ++i) {
        put_i16_le(p + 0, quantize_i16(st->joints[i].pos_rad, 1000.0f));
        put_i16_le(p + 2, quantize_i16(st->joints[i].vel_rad_s, 1000.0f));
        put_i16_le(p + 4, quantize_i16(st->joints[i].tor_nm, 1000.0f));
        p[6] = (uint8_t)st->joints[i].temp_c;
        p[7] = st->joints[i].flags;
        p += F405_JOINT_BYTES;
    }
    const uint16_t crc = f405_crc16_ccitt(out + 2, 2u + F405_UP_LEN_FIELD);
    put_u16_le(out + 4 + F405_UP_LEN_FIELD, crc);
    return true;
}
