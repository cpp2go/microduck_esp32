# SPDX-License-Identifier: MIT
"""编解码单测：对照固件 host_test/ut_s288_codec_test.cpp 金标。"""

from __future__ import annotations

import math
import struct
import unittest

from s288_pc.codec import (
    CMD_LEN,
    FBK_LEN,
    MODE_FOC,
    RATIO,
    build_control,
    crc32,
    parse_feedback,
)


def make_feedback_frame(
    servo_id: int,
    *,
    mode: int = MODE_FOC,
    timeout: bool = True,
    pos_rad: float = 0.0,
    spd_rad_s: float = 0.0,
    tor_nm: float = 0.0,
) -> bytes:
    """构造合法 26 B 反馈帧（布局对齐 ut_s288_parse_feedback）。"""
    mode_byte = (servo_id & 0x0F) | ((mode & 0x07) << 4) | ((1 if timeout else 0) << 7)
    torque = int(round(tor_nm / RATIO * 256000.0))
    speed = int(round(spd_rad_s * RATIO * 2.56 / math.pi / 2.0))
    pos = int(round(pos_rad * RATIO * 32768.0 / math.pi / 2.0))
    body = bytearray(19)
    body[0] = 25  # temp
    body[1] = 0  # sensor
    body[2] = 50  # vol
    struct.pack_into("<h", body, 3, torque)
    struct.pack_into("<h", body, 5, speed)
    struct.pack_into("<i", body, 7, pos)
    mid = bytes((mode_byte,)) + bytes(body)
    assert len(mid) == 20
    crc = crc32(mid)
    return bytes((0xFC, 0xEE)) + mid + struct.pack("<I", crc)


class TestCodec(unittest.TestCase):
    def test_golden_crc_matches_firmware_host_test(self) -> None:
        pkt = build_control(0, MODE_FOC, True, 0.0, 0.0, 0.0, 10.0, 0.5)
        self.assertEqual(len(pkt), CMD_LEN)
        self.assertEqual(pkt[0], 0xFE)
        self.assertEqual(pkt[1], 0xEE)
        # mode_byte: id=0, mode=1, timeout=1 → 0x90
        self.assertEqual(pkt[2], 0x90)
        self.assertEqual(pkt[3], 0x00)
        crc = struct.unpack_from("<I", pkt, 16)[0]
        self.assertEqual(crc, crc32(pkt[:16]))
        self.assertEqual(crc, 0xE6990EC6)

    def test_id_mode_timeout_packing(self) -> None:
        pkt = build_control(1, MODE_FOC, False, 0.0, 0.0, 0.1, 1.0, 0.1)
        self.assertEqual(pkt[2] & 0x0F, 1)
        self.assertEqual((pkt[2] >> 4) & 7, 1)
        self.assertEqual(pkt[2] & 0x80, 0)
        pos_raw = struct.unpack_from("<i", pkt, 8)[0]
        back = 2.0 * math.pi * float(pos_raw) / 32768.0 / RATIO
        self.assertAlmostEqual(back, 0.1, places=3)

    def test_crc_truncation_rule(self) -> None:
        fifteen = bytes(15)
        self.assertEqual(crc32(fifteen), crc32(fifteen[:12]))

    def test_feedback_roundtrip(self) -> None:
        frame = make_feedback_frame(3, pos_rad=0.05, spd_rad_s=-0.02, tor_nm=0.1)
        self.assertEqual(len(frame), FBK_LEN)
        fbk = parse_feedback(frame)
        self.assertIsNotNone(fbk)
        assert fbk is not None
        self.assertEqual(fbk.id, 3)
        self.assertEqual(fbk.mode, MODE_FOC)
        self.assertTrue(fbk.timeout)
        self.assertAlmostEqual(fbk.output_pos, 0.05, places=3)
        self.assertAlmostEqual(fbk.output_spd, -0.02, places=2)
        self.assertAlmostEqual(fbk.output_tor, 0.1, places=2)

    def test_bad_header_or_crc(self) -> None:
        frame = bytearray(make_feedback_frame(0))
        frame[0] = 0x00
        self.assertIsNone(parse_feedback(frame))
        frame = bytearray(make_feedback_frame(0))
        frame[22] ^= 0xFF
        self.assertIsNone(parse_feedback(frame))


if __name__ == "__main__":
    unittest.main()
