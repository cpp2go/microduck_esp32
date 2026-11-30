// Host-side Unitree S288 SPI 8N1 bitstream packer/decoder tests (no hardware / no ESP-IDF).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

extern "C" {
#include "ut_s288_codec.h"
#include "ut_s288_spi_bitstream.h"
}

namespace {

static void set_bit(std::vector<uint8_t> &buf, size_t idx, uint8_t val)
{
    const size_t need = (idx >> 3) + 1;
    if (buf.size() < need) {
        buf.resize(need, 0xFFu);
    }
    const uint8_t mask = static_cast<uint8_t>(0x80u >> (idx & 7u));
    if (val) {
        buf[idx >> 3] |= mask;
    } else {
        buf[idx >> 3] &= static_cast<uint8_t>(~mask);
    }
}

static uint8_t get_bit(const std::vector<uint8_t> &buf, size_t idx)
{
    return static_cast<uint8_t>((buf[idx >> 3] >> (7u - (idx & 7u))) & 1u);
}

static void append_bits(std::vector<uint8_t> &buf, size_t &bit_cursor, uint8_t level, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        set_bit(buf, bit_cursor++, level);
    }
}

static void append_encoded_bytes(std::vector<uint8_t> &buf, size_t &bit_cursor,
                                 const uint8_t *data, size_t len, uint8_t os,
                                 size_t inter_byte_idle_bits = 0)
{
    std::vector<uint8_t> tmp(ut_s288_spi_encoded_bytes(len, os), 0xFFu);
    size_t bits = 0;
    const size_t nbytes = ut_s288_spi_encode(data, len, os, tmp.data(), tmp.size(), &bits);
    if (nbytes == 0 || bits != len * 10u * os) {
        return;
    }
    if (inter_byte_idle_bits == 0) {
        for (size_t i = 0; i < bits; ++i) {
            set_bit(buf, bit_cursor++, get_bit(tmp, i));
        }
    } else {
        const size_t byte_bits = 10u * os;
        for (size_t b = 0; b < len; ++b) {
            for (size_t k = 0; k < byte_bits; ++k) {
                set_bit(buf, bit_cursor++, get_bit(tmp, b * byte_bits + k));
            }
            if (b + 1 < len) {
                append_bits(buf, bit_cursor, 1, inter_byte_idle_bits);
            }
        }
    }
}

static void build_valid_feedback(uint8_t id, uint8_t mode, bool timeout,
                                 int16_t torque_raw, int16_t speed_raw, int32_t pos_raw,
                                 uint8_t out[UT_S288_FBK_LEN])
{
    std::memset(out, 0, UT_S288_FBK_LEN);
    out[0] = 0xFCu;
    out[1] = 0xEEu;
    out[2] = static_cast<uint8_t>((id & 0x0Fu) | ((mode & 0x07u) << 4) | ((timeout ? 1u : 0u) << 7));
    // fbk = out + 3: [0..2]=temp/sensor/vol, [3..4]=torque, [5..6]=speed, [7..10]=pos
    uint8_t *fbk = out + 3;
    fbk[0] = 35;
    fbk[1] = 1;
    fbk[2] = 24;
    fbk[3] = static_cast<uint8_t>(torque_raw & 0xFF);
    fbk[4] = static_cast<uint8_t>((torque_raw >> 8) & 0xFF);
    fbk[5] = static_cast<uint8_t>(speed_raw & 0xFF);
    fbk[6] = static_cast<uint8_t>((speed_raw >> 8) & 0xFF);
    fbk[7] = static_cast<uint8_t>(pos_raw & 0xFF);
    fbk[8] = static_cast<uint8_t>((pos_raw >> 8) & 0xFF);
    fbk[9] = static_cast<uint8_t>((pos_raw >> 16) & 0xFF);
    fbk[10] = static_cast<uint8_t>((pos_raw >> 24) & 0xFF);
    const uint32_t crc = ut_s288_crc32(out + 2, 20);
    out[22] = static_cast<uint8_t>(crc & 0xFFu);
    out[23] = static_cast<uint8_t>((crc >> 8) & 0xFFu);
    out[24] = static_cast<uint8_t>((crc >> 16) & 0xFFu);
    out[25] = static_cast<uint8_t>((crc >> 24) & 0xFFu);
}

static int test_waveform_layout()
{
    int fails = 0;
    // 0x55 = 0b01010101 -> UART 8N1 (LSB first): 0(start), 1,0,1,0,1,0,1,0, 1(stop)
    const uint8_t b = 0x55u;
    uint8_t out1[4] = {0};
    size_t bits = 0;
    if (ut_s288_spi_encode(&b, 1, 1, out1, sizeof(out1), &bits) != 2 || bits != 10) {
        std::printf("FAIL waveform os=1 size\n");
        ++fails;
    } else if (out1[0] != 0x55u || out1[1] != 0x7Fu) {
        std::printf("FAIL waveform os=1 bytes got %02x %02x\n", out1[0], out1[1]);
        ++fails;
    }

    // 0xFE = 0b11111110 -> UART: start(0), D0(0), D1..D7(1), stop(1)
    // At os=4: 8 zeros followed by 32 ones -> 0x00, 0xFF, 0xFF, 0xFF, 0xFF
    const uint8_t fe = 0xFEu;
    uint8_t out4[8] = {0};
    if (ut_s288_spi_encode(&fe, 1, 4, out4, sizeof(out4), &bits) != 5 || bits != 40) {
        std::printf("FAIL waveform os=4 size\n");
        ++fails;
    } else if (out4[0] != 0x00u || out4[1] != 0xFFu || out4[2] != 0xFFu ||
               out4[3] != 0xFFu || out4[4] != 0xFFu) {
        std::printf("FAIL waveform os=4 content\n");
        ++fails;
    }

    // Window sizing sanity check
    if (ut_s288_spi_window_bytes(6000000, 4, 500) != 1500) {
        std::printf("FAIL window_bytes 6M x4 500us got %zu\n",
                    ut_s288_spi_window_bytes(6000000, 4, 500));
        ++fails;
    }
    if (ut_s288_spi_window_bytes(6000000, 4, 1) < ut_s288_spi_encoded_bytes(UT_S288_FBK_LEN, 4)) {
        std::printf("FAIL window_bytes min floor\n");
        ++fails;
    }
    return fails;
}

static int test_roundtrip_all_oversamples()
{
    int fails = 0;
    const uint8_t oversamples[] = {1, 2, 4, 8};

    // 1) All 256 byte values round-trip
    uint8_t all256[256];
    for (int i = 0; i < 256; ++i) {
        all256[i] = static_cast<uint8_t>(i);
    }

    // 2) Real S288 20-byte command packet
    uint8_t cmd[UT_S288_CMD_LEN];
    ut_s288_build_control(5, UT_S288_MODE_FOC, true, 0.25f, -1.5f, 0.42f, 10.0f, 1.0f, cmd);

    // 3) Real S288 26-byte feedback packet
    uint8_t fbk_raw[UT_S288_FBK_LEN];
    build_valid_feedback(5, UT_S288_MODE_FOC, true, 1200, -450, 123456, fbk_raw);
    ut_s288_feedback_t expect_fbk;
    if (!ut_s288_parse_feedback(fbk_raw, &expect_fbk)) {
        std::printf("FAIL internal test feedback build\n");
        return 1;
    }

    for (uint8_t os : oversamples) {
        // All 256 bytes
        std::vector<uint8_t> spi_buf(ut_s288_spi_encoded_bytes(sizeof(all256), os));
        size_t bits = 0;
        const size_t nbytes = ut_s288_spi_encode(all256, sizeof(all256), os, spi_buf.data(), spi_buf.size(), &bits);
        uint8_t dec256[256] = {0};
        const size_t got = ut_s288_spi_decode_bytes(spi_buf.data(), nbytes, 0, os, dec256, sizeof(dec256));
        if (got != sizeof(all256) || std::memcmp(dec256, all256, sizeof(all256)) != 0) {
            std::printf("FAIL all256 roundtrip os=%u got=%zu\n", os, got);
            ++fails;
        }

        // 20-byte command round-trip
        std::vector<uint8_t> cmd_spi(ut_s288_spi_encoded_bytes(sizeof(cmd), os));
        const size_t cmd_n = ut_s288_spi_encode(cmd, sizeof(cmd), os, cmd_spi.data(), cmd_spi.size(), &bits);
        uint8_t dec_cmd[UT_S288_CMD_LEN] = {0};
        const size_t got_cmd = ut_s288_spi_decode_bytes(cmd_spi.data(), cmd_n, 0, os, dec_cmd, sizeof(dec_cmd));
        if (got_cmd != sizeof(cmd) || std::memcmp(dec_cmd, cmd, sizeof(cmd)) != 0) {
            std::printf("FAIL cmd20 roundtrip os=%u got=%zu\n", os, got_cmd);
            ++fails;
        }

        // 26-byte feedback direct encode -> decode_feedback
        std::vector<uint8_t> fbk_spi(ut_s288_spi_encoded_bytes(sizeof(fbk_raw), os));
        const size_t fbk_n = ut_s288_spi_encode(fbk_raw, sizeof(fbk_raw), os, fbk_spi.data(), fbk_spi.size(), &bits);
        uint8_t got_raw[UT_S288_FBK_LEN] = {0};
        ut_s288_feedback_t got_fbk{};
        if (!ut_s288_spi_decode_feedback(fbk_spi.data(), fbk_n, 0, os, 5, got_raw, &got_fbk)) {
            std::printf("FAIL fbk26 roundtrip os=%u\n", os);
            ++fails;
        } else if (std::memcmp(got_raw, fbk_raw, UT_S288_FBK_LEN) != 0 ||
                   got_fbk.id != expect_fbk.id ||
                   std::fabs(got_fbk.output_pos - expect_fbk.output_pos) > 1e-6f ||
                   std::fabs(got_fbk.output_spd - expect_fbk.output_spd) > 1e-6f ||
                   std::fabs(got_fbk.output_tor - expect_fbk.output_tor) > 1e-6f) {
            std::printf("FAIL fbk26 mismatch os=%u\n", os);
            ++fails;
        }
    }
    return fails;
}

static int test_start_bit_offsets_and_drift()
{
    int fails = 0;
    uint8_t fbk_raw[UT_S288_FBK_LEN];
    build_valid_feedback(3, UT_S288_MODE_FOC, false, -300, 800, -54321, fbk_raw);

    const uint8_t oversamples[] = {1, 2, 4, 8};
    for (uint8_t os : oversamples) {
        // Test every sub-byte bit offset (0..15) of leading idle-high bits before start edge
        for (size_t offset = 0; offset < 16; ++offset) {
            std::vector<uint8_t> stream;
            size_t cursor = 0;
            append_bits(stream, cursor, 1, offset);
            append_encoded_bytes(stream, cursor, fbk_raw, UT_S288_FBK_LEN, os);
            append_bits(stream, cursor, 1, 32);

            uint8_t got_raw[UT_S288_FBK_LEN] = {0};
            ut_s288_feedback_t parsed{};
            if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 3, got_raw, &parsed) ||
                std::memcmp(got_raw, fbk_raw, UT_S288_FBK_LEN) != 0) {
                std::printf("FAIL start offset os=%u offset=%zu\n", os, offset);
                ++fails;
            }
        }
    }

    // Slight baud rate drift at os=4: servo ~2.5% faster (stop bit shortened by 1 sample each byte)
    {
        const uint8_t os = 4;
        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 23);
        for (size_t i = 0; i < UT_S288_FBK_LEN; ++i) {
            const uint16_t frame = static_cast<uint16_t>((static_cast<uint16_t>(fbk_raw[i]) << 1) | (1u << 9));
            for (unsigned u = 0; u < 10u; ++u) {
                const uint8_t lvl = static_cast<uint8_t>((frame >> u) & 1u);
                // Shorten stop bit from 4 samples to 3 samples (2.5% faster transmitter)
                const size_t rep = (u == 9u) ? 3u : 4u;
                append_bits(stream, cursor, lvl, rep);
            }
        }
        append_bits(stream, cursor, 1, 32);
        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 3, nullptr, &parsed)) {
            std::printf("FAIL fast-transmitter clock drift os=4\n");
            ++fails;
        }
    }

    // Inter-byte idle gaps inside feedback frame (os=4)
    {
        const uint8_t os = 4;
        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 19);
        append_encoded_bytes(stream, cursor, fbk_raw, UT_S288_FBK_LEN, os, 5);
        append_bits(stream, cursor, 1, 32);
        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 3, nullptr, &parsed)) {
            std::printf("FAIL inter-byte idle gap os=4\n");
            ++fails;
        }
    }

    return fails;
}

static int test_leading_noise_glitches_and_resync()
{
    int fails = 0;
    uint8_t fbk_good[UT_S288_FBK_LEN];
    build_valid_feedback(7, UT_S288_MODE_FOC, true, 500, 100, 98765, fbk_good);

    // Case 1: Leading idle + narrow glitches + stuck-low burst + random garbage bytes before valid frame
    const uint8_t oversamples[] = {1, 2, 4};
    for (uint8_t os : oversamples) {
        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 17);
        // Narrow low glitches
        append_bits(stream, cursor, 0, 1);
        append_bits(stream, cursor, 1, 9);
        append_bits(stream, cursor, 0, 2);
        append_bits(stream, cursor, 1, 11);
        // Long low noise burst (framing error)
        append_bits(stream, cursor, 0, 27u * os);
        append_bits(stream, cursor, 1, 13u * os);
        // Garbage bytes including partial header 0xFC
        const uint8_t junk[] = {0x00, 0xAA, 0x55, 0xFC, 0x12, 0xEE};
        append_encoded_bytes(stream, cursor, junk, sizeof(junk), os);
        append_bits(stream, cursor, 1, 7);
        append_encoded_bytes(stream, cursor, fbk_good, UT_S288_FBK_LEN, os);
        append_bits(stream, cursor, 1, 40);

        uint8_t got_raw[UT_S288_FBK_LEN] = {0};
        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 7, got_raw, &parsed) ||
            std::memcmp(got_raw, fbk_good, UT_S288_FBK_LEN) != 0) {
            std::printf("FAIL leading noise/glitches os=%u\n", os);
            ++fails;
        }
    }

    // Case 2: False FC EE header with bad CRC followed immediately by real frame (overlapping 26B window!)
    for (uint8_t os : oversamples) {
        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 13);
        const uint8_t false_hdr[] = {0xFC, 0xEE, 0x97, 0x01, 0x02}; // 5 bytes before real FC EE
        append_encoded_bytes(stream, cursor, false_hdr, sizeof(false_hdr), os);
        append_encoded_bytes(stream, cursor, fbk_good, UT_S288_FBK_LEN, os);
        append_bits(stream, cursor, 1, 32);

        uint8_t got_raw[UT_S288_FBK_LEN] = {0};
        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 7, got_raw, &parsed) ||
            std::memcmp(got_raw, fbk_good, UT_S288_FBK_LEN) != 0) {
            std::printf("FAIL overlapping false FC EE resync os=%u\n", os);
            ++fails;
        }
    }

    // Case 3: Noise pulse closely preceding 0xFC that would swallow 0xFC start bit in a naive byte decoder
    {
        const uint8_t os = 4;
        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 16);
        // 4 samples low (looks like a start bit), then 16 samples high (4 UART bits),
        // then real 0xFC starts at bit 5 of the fake byte -> fake byte's stop bit lands on 0xFC's high data bits!
        append_bits(stream, cursor, 0, 4);
        append_bits(stream, cursor, 1, 16);
        append_encoded_bytes(stream, cursor, fbk_good, UT_S288_FBK_LEN, os);
        append_bits(stream, cursor, 1, 40);

        uint8_t got_raw[UT_S288_FBK_LEN] = {0};
        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 7, got_raw, &parsed) ||
            std::memcmp(got_raw, fbk_good, UT_S288_FBK_LEN) != 0) {
            std::printf("FAIL byte-boundary-swallowing noise resync os=4\n");
            ++fails;
        }
    }

    // Case 4: Valid CRC frame with wrong servo ID followed by valid frame with expected ID
    {
        const uint8_t os = 4;
        uint8_t fbk_wrong_id[UT_S288_FBK_LEN];
        build_valid_feedback(2, UT_S288_MODE_FOC, true, 10, 20, 30, fbk_wrong_id);

        std::vector<uint8_t> stream;
        size_t cursor = 0;
        append_bits(stream, cursor, 1, 12);
        append_encoded_bytes(stream, cursor, fbk_wrong_id, UT_S288_FBK_LEN, os);
        append_bits(stream, cursor, 1, 20);
        append_encoded_bytes(stream, cursor, fbk_good, UT_S288_FBK_LEN, os);
        append_bits(stream, cursor, 1, 32);

        ut_s288_feedback_t parsed{};
        if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), 0, os, 7, nullptr, &parsed) ||
            parsed.id != 7) {
            std::printf("FAIL wrong-ID resync\n");
            ++fails;
        }
        // Only wrong-ID present must fail for expected_id=7
        std::vector<uint8_t> only_wrong(ut_s288_spi_encoded_bytes(UT_S288_FBK_LEN, os));
        ut_s288_spi_encode(fbk_wrong_id, UT_S288_FBK_LEN, os, only_wrong.data(), only_wrong.size(), nullptr);
        if (ut_s288_spi_decode_feedback(only_wrong.data(), only_wrong.size(), 0, os, 7, nullptr, &parsed)) {
            std::printf("FAIL accepted wrong ID\n");
            ++fails;
        }
    }

    // Case 5: Corrupted CRC must fail
    {
        const uint8_t os = 4;
        uint8_t fbk_bad_crc[UT_S288_FBK_LEN];
        std::memcpy(fbk_bad_crc, fbk_good, UT_S288_FBK_LEN);
        fbk_bad_crc[25] ^= 0x01u;
        std::vector<uint8_t> bad_spi(ut_s288_spi_encoded_bytes(UT_S288_FBK_LEN, os));
        ut_s288_spi_encode(fbk_bad_crc, UT_S288_FBK_LEN, os, bad_spi.data(), bad_spi.size(), nullptr);
        ut_s288_feedback_t parsed{};
        if (ut_s288_spi_decode_feedback(bad_spi.data(), bad_spi.size(), 0, os, 7, nullptr, &parsed)) {
            std::printf("FAIL accepted bad CRC\n");
            ++fails;
        }
    }

    return fails;
}

static int test_tx_echo_discard()
{
    int fails = 0;
    const uint8_t os = 4;

    // Simulate single full-duplex transfer:
    // [1B 0xFF preamble] + [TX echo (even containing a valid stale feedback frame!)] + [idle turnaround] + [real RX feedback]
    uint8_t stale_fbk[UT_S288_FBK_LEN];
    uint8_t real_fbk[UT_S288_FBK_LEN];
    build_valid_feedback(4, UT_S288_MODE_FOC, true, 111, 222, 33333, stale_fbk);
    build_valid_feedback(4, UT_S288_MODE_FOC, true, 444, -555, 66666, real_fbk);

    std::vector<uint8_t> stream;
    size_t cursor = 0;
    append_bits(stream, cursor, 1, 8); // 1 byte preamble
    append_encoded_bytes(stream, cursor, stale_fbk, UT_S288_FBK_LEN, os);
    const size_t skip_bits = cursor; // everything up to here is TX echo to discard
    append_bits(stream, cursor, 1, 150); // simulated turnaround delay (idle high)
    append_encoded_bytes(stream, cursor, real_fbk, UT_S288_FBK_LEN, os);
    append_bits(stream, cursor, 1, 64);

    uint8_t got_raw[UT_S288_FBK_LEN] = {0};
    ut_s288_feedback_t parsed{};
    if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), skip_bits, os, 4, got_raw, &parsed) ||
        std::memcmp(got_raw, real_fbk, UT_S288_FBK_LEN) != 0) {
        std::printf("FAIL TX echo discard did not isolate real RX feedback\n");
        ++fails;
    }

    // Also test realistic 20B cmd TX echo + turnaround + 26B RX feedback
    uint8_t cmd[UT_S288_CMD_LEN];
    ut_s288_build_control(4, UT_S288_MODE_FOC, true, 0.0f, 0.0f, 0.5f, 10.0f, 1.0f, cmd);
    stream.clear();
    cursor = 0;
    append_bits(stream, cursor, 1, 8);
    append_encoded_bytes(stream, cursor, cmd, UT_S288_CMD_LEN, os);
    const size_t cmd_skip = cursor;
    append_bits(stream, cursor, 1, 240); // ~10 us @ 24 MHz
    append_encoded_bytes(stream, cursor, real_fbk, UT_S288_FBK_LEN, os);
    append_bits(stream, cursor, 1, 80);

    std::memset(got_raw, 0, sizeof(got_raw));
    if (!ut_s288_spi_decode_feedback(stream.data(), stream.size(), cmd_skip, os, 4, got_raw, &parsed) ||
        std::memcmp(got_raw, real_fbk, UT_S288_FBK_LEN) != 0) {
        std::printf("FAIL cmd20 TX echo + fbk26 RX\n");
        ++fails;
    }

    // Invalid oversample factors must be rejected
    if (ut_s288_spi_oversample_valid(0) || ut_s288_spi_oversample_valid(3) ||
        ut_s288_spi_oversample_valid(5) || ut_s288_spi_oversample_valid(16)) {
        std::printf("FAIL invalid oversample accepted\n");
        ++fails;
    }

    return fails;
}

} // namespace

int main()
{
    int fails = 0;
    fails += test_waveform_layout();
    fails += test_roundtrip_all_oversamples();
    fails += test_start_bit_offsets_and_drift();
    fails += test_leading_noise_glitches_and_resync();
    fails += test_tx_echo_discard();

    if (fails) {
        std::printf("ut_s288_spi_bitstream: %d FAIL\n", fails);
        return 2;
    }
    std::printf("ut_s288_spi_bitstream: PASS (os=1/2/4/8, offsets, drift, noise/resync, TX echo discard)\n");
    return 0;
}
