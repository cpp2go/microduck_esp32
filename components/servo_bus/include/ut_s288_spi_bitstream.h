// SPDX-License-Identifier: MIT
// Unitree S288 SPI-emulated 8N1 UART bitstream packer/decoder (host-testable, no ESP-IDF).
// Bit order matches ESP-IDF default SPI MSB-first wire order (bit 7 first, bit 0 last).
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ut_s288_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/// Return true if oversample is one of the supported factors (1, 2, 4, 8).
bool ut_s288_spi_oversample_valid(uint8_t oversample);

/// Number of SPI sample bits produced when encoding data_len UART 8N1 bytes.
size_t ut_s288_spi_encoded_bits(size_t data_len, uint8_t oversample);

/// Number of SPI bytes (ceil to whole bytes, padded with idle-high 1s) for data_len bytes.
size_t ut_s288_spi_encoded_bytes(size_t data_len, uint8_t oversample);

/// Number of SPI bytes needed to cover an RX capture window of window_us microseconds.
/// Always at least enough bytes to hold one UT_S288_FBK_LEN feedback frame.
size_t ut_s288_spi_window_bytes(uint32_t baud, uint8_t oversample, uint32_t window_us);

/// Encode UART 8N1 bytes (start=0, 8 data bits LSB-first, stop=1) into an oversampled
/// SPI MSB-first buffer. Trailing unused bits in the final byte are padded with 1 (idle high).
/// Returns the number of SPI bytes written, or 0 on invalid arguments / insufficient dst_cap.
size_t ut_s288_spi_encode(const uint8_t *src, size_t src_len, uint8_t oversample,
                          uint8_t *dst, size_t dst_cap, size_t *out_bits);

/// Decode oversampled SPI MSB-first samples (skipping skip_bits leading samples, e.g. TX echo)
/// into UART 8N1 bytes by detecting start-bit falling edges and sampling bit centers.
/// Returns the number of decoded bytes written to out_bytes.
size_t ut_s288_spi_decode_bytes(const uint8_t *rx_buf, size_t rx_len, size_t skip_bits,
                                uint8_t oversample, uint8_t *out_bytes, size_t out_cap);

/// Search oversampled SPI RX samples (after discarding skip_bits leading samples) for a valid
/// 26-byte Unitree S288 feedback frame (0xFC 0xEE header + valid CRC-32 via ut_s288_parse_feedback).
/// If expected_id >= 0, requires parsed.id == expected_id; resynchronizes on header/CRC/ID mismatch.
bool ut_s288_spi_decode_feedback(const uint8_t *rx_buf, size_t rx_len, size_t skip_bits,
                                 uint8_t oversample, int expected_id,
                                 uint8_t raw_out[UT_S288_FBK_LEN], ut_s288_feedback_t *fbk_out);

#ifdef __cplusplus
}
#endif
