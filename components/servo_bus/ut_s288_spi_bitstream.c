// SPDX-License-Identifier: MIT
//
// Hardware-independent SPI bitstream 8N1 UART codec for Unitree S288 (no ESP-IDF deps).
// SPI wire order: MSB-first (bit 7 transmitted/sampled earliest, bit 0 latest).
// UART frame: 1 start bit (0), 8 data bits (LSB first), 1 stop bit (1); idle line is high (1).

#include "ut_s288_spi_bitstream.h"

#include <string.h>

static inline uint8_t sample_bit(const uint8_t *buf, size_t idx)
{
    return (uint8_t)((buf[idx >> 3] >> (7u - (idx & 7u))) & 1u);
}

static inline void clear_bit(uint8_t *buf, size_t idx)
{
    buf[idx >> 3] &= (uint8_t)~(0x80u >> (idx & 7u));
}

bool ut_s288_spi_oversample_valid(uint8_t oversample)
{
    return oversample == 1u || oversample == 2u || oversample == 4u || oversample == 8u;
}

size_t ut_s288_spi_encoded_bits(size_t data_len, uint8_t oversample)
{
    if (!ut_s288_spi_oversample_valid(oversample)) {
        return 0;
    }
    return data_len * 10u * (size_t)oversample;
}

size_t ut_s288_spi_encoded_bytes(size_t data_len, uint8_t oversample)
{
    const size_t bits = ut_s288_spi_encoded_bits(data_len, oversample);
    return (bits + 7u) / 8u;
}

size_t ut_s288_spi_window_bytes(uint32_t baud, uint8_t oversample, uint32_t window_us)
{
    if (!ut_s288_spi_oversample_valid(oversample) || baud == 0u || window_us == 0u) {
        return 0;
    }
    const uint64_t bits = ((uint64_t)baud * (uint64_t)oversample * (uint64_t)window_us + 999999ULL) / 1000000ULL;
    size_t bytes = (size_t)((bits + 7ULL) / 8ULL);
    const size_t min_bytes = ut_s288_spi_encoded_bytes(UT_S288_FBK_LEN, oversample);
    if (bytes < min_bytes) {
        bytes = min_bytes;
    }
    return bytes;
}

size_t ut_s288_spi_encode(const uint8_t *src, size_t src_len, uint8_t oversample,
                          uint8_t *dst, size_t dst_cap, size_t *out_bits)
{
    if (!src || !dst || src_len == 0u || !ut_s288_spi_oversample_valid(oversample)) {
        if (out_bits) {
            *out_bits = 0;
        }
        return 0;
    }
    const size_t total_bits = ut_s288_spi_encoded_bits(src_len, oversample);
    const size_t total_bytes = (total_bits + 7u) / 8u;
    if (dst_cap < total_bytes) {
        if (out_bits) {
            *out_bits = 0;
        }
        return 0;
    }

    /* Pre-fill with idle high (1) so stop bits and trailing padding stay high. */
    memset(dst, 0xFF, total_bytes);

    size_t bit_pos = 0;
    for (size_t i = 0; i < src_len; ++i) {
        /* 10-bit UART frame: bit0 = start(0), bit1..8 = data LSB-first, bit9 = stop(1). */
        const uint16_t frame = (uint16_t)(((uint16_t)src[i] << 1) | (1u << 9));
        for (unsigned u = 0; u < 10u; ++u) {
            const uint8_t level = (uint8_t)((frame >> u) & 1u);
            if (level == 0u) {
                for (uint8_t s = 0; s < oversample; ++s) {
                    clear_bit(dst, bit_pos + s);
                }
            }
            bit_pos += oversample;
        }
    }

    if (out_bits) {
        *out_bits = total_bits;
    }
    return total_bytes;
}

static bool decode_byte_at(const uint8_t *rx_buf, size_t total_bits, size_t start_idx,
                           uint8_t oversample, uint8_t *out_byte, size_t *next_pos)
{
    const size_t os = (size_t)oversample;
    const size_t half = os / 2u;
    const size_t stop_idx = start_idx + 9u * os + half;
    if (stop_idx >= total_bits) {
        return false;
    }
    if (sample_bit(rx_buf, start_idx + half) != 0u) {
        return false;
    }
    if (sample_bit(rx_buf, stop_idx) != 1u) {
        return false;
    }

    uint8_t val = 0;
    for (unsigned bit = 0; bit < 8u; ++bit) {
        const size_t idx = start_idx + (size_t)(bit + 1u) * os + half;
        if (sample_bit(rx_buf, idx)) {
            val |= (uint8_t)(1u << bit);
        }
    }

    *out_byte = val;
    /* Advance just past stop-bit center so an early next start edge is still caught. */
    *next_pos = stop_idx + 1u;
    return true;
}

size_t ut_s288_spi_decode_bytes(const uint8_t *rx_buf, size_t rx_len, size_t skip_bits,
                                uint8_t oversample, uint8_t *out_bytes, size_t out_cap)
{
    if (!rx_buf || !out_bytes || rx_len == 0u || out_cap == 0u ||
        !ut_s288_spi_oversample_valid(oversample)) {
        return 0;
    }

    const size_t total_bits = rx_len * 8u;
    const size_t os = (size_t)oversample;
    const size_t min_frame_bits = 9u * os + (os / 2u) + 1u;
    if (skip_bits >= total_bits || total_bits - skip_bits < min_frame_bits) {
        return 0;
    }

    size_t out_count = 0;
    size_t pos = skip_bits;
    /* Assume bus was idle high prior to skip_bits (TX ends on a stop bit / idle high). */
    bool prev_high = true;

    while (pos + min_frame_bits <= total_bits && out_count < out_cap) {
        const uint8_t level = sample_bit(rx_buf, pos);
        if (level != 0u) {
            prev_high = true;
            ++pos;
            continue;
        }
        if (!prev_high) {
            ++pos;
            continue;
        }

        uint8_t decoded = 0;
        size_t next_pos = 0;
        if (decode_byte_at(rx_buf, total_bits, pos, oversample, &decoded, &next_pos)) {
            out_bytes[out_count++] = decoded;
            pos = next_pos;
            prev_high = true;
        } else {
            /* Glitch or framing error: step forward and wait for line to return high. */
            prev_high = false;
            ++pos;
        }
    }

    return out_count;
}

static bool try_decode_feedback_at(const uint8_t *rx_buf, size_t total_bits, size_t start_edge,
                                   uint8_t oversample, int expected_id,
                                   uint8_t raw_out[UT_S288_FBK_LEN], ut_s288_feedback_t *fbk_out)
{
    uint8_t cand[UT_S288_FBK_LEN];
    size_t pos = 0;
    if (!decode_byte_at(rx_buf, total_bits, start_edge, oversample, &cand[0], &pos)) {
        return false;
    }
    if (cand[0] != 0xFCu) {
        return false;
    }

    /* Allow modest inter-byte idle gap inside one servo response frame. */
    const size_t max_gap_bits = 16u * 10u * (size_t)oversample;
    for (size_t i = 1; i < UT_S288_FBK_LEN; ++i) {
        size_t gap = 0;
        while (pos < total_bits && sample_bit(rx_buf, pos) != 0u) {
            ++pos;
            if (++gap > max_gap_bits) {
                return false;
            }
        }
        if (pos >= total_bits) {
            return false;
        }
        if (!decode_byte_at(rx_buf, total_bits, pos, oversample, &cand[i], &pos)) {
            return false;
        }
        if (i == 1u && cand[1] != 0xEEu) {
            return false;
        }
    }

    ut_s288_feedback_t parsed;
    if (!ut_s288_parse_feedback(cand, &parsed)) {
        return false;
    }
    if (expected_id >= 0 && parsed.id != (uint8_t)expected_id) {
        return false;
    }

    if (raw_out) {
        memcpy(raw_out, cand, UT_S288_FBK_LEN);
    }
    if (fbk_out) {
        *fbk_out = parsed;
    }
    return true;
}

bool ut_s288_spi_decode_feedback(const uint8_t *rx_buf, size_t rx_len, size_t skip_bits,
                                 uint8_t oversample, int expected_id,
                                 uint8_t raw_out[UT_S288_FBK_LEN], ut_s288_feedback_t *fbk_out)
{
    if (!rx_buf || rx_len == 0u || !ut_s288_spi_oversample_valid(oversample)) {
        return false;
    }

    const size_t total_bits = rx_len * 8u;
    const size_t os = (size_t)oversample;
    /* Lower bound on remaining bits needed for 26 bytes (last stop bit sampled at +9*os+half). */
    const size_t min_pkt_bits = (size_t)(UT_S288_FBK_LEN - 1u) * (9u * os + os / 2u + 1u) +
                                (9u * os + os / 2u + 1u);
    if (skip_bits >= total_bits || total_bits - skip_bits < min_pkt_bits) {
        return false;
    }

    /* Scan candidate start-bit falling edges; resync automatically if header/CRC/ID fails. */
    bool prev_high = true;
    const size_t limit = total_bits - min_pkt_bits;
    for (size_t pos = skip_bits; pos <= limit; ++pos) {
        const uint8_t level = sample_bit(rx_buf, pos);
        if (level != 0u) {
            prev_high = true;
            continue;
        }
        if (!prev_high) {
            continue;
        }
        prev_high = false;

        if (try_decode_feedback_at(rx_buf, total_bits, pos, oversample, expected_id, raw_out, fbk_out)) {
            return true;
        }
    }

    return false;
}
