# SPDX-License-Identifier: MIT
"""TX 回显丢弃纯函数单测。"""

from __future__ import annotations

import unittest

from s288_pc.echo import discard_tx_echo, strip_exact_echo


class TestEcho(unittest.TestCase):
    def test_full_echo_then_payload(self) -> None:
        sent = bytes(range(20))
        reply = bytes([0xFC, 0xEE]) + bytes(24)
        rx = sent + reply
        result = discard_tx_echo(sent, rx)
        self.assertTrue(result.ok)
        self.assertEqual(result.matched, 20)
        self.assertEqual(result.remaining, reply)

    def test_partial_echo(self) -> None:
        sent = b"ABCDEFGH"
        rx = b"ABCD"
        result = discard_tx_echo(sent, rx)
        self.assertFalse(result.ok)
        self.assertEqual(result.matched, 4)
        self.assertEqual(result.remaining, b"")

    def test_mismatch_keeps_buffer(self) -> None:
        sent = b"\xFE\xEE\x90\x00"
        rx = b"\xFC\xEE\x90\x00XXXX"
        result = discard_tx_echo(sent, rx)
        self.assertFalse(result.ok)
        self.assertEqual(result.matched, 0)
        self.assertEqual(result.remaining, rx)

    def test_strip_exact_ok_and_error(self) -> None:
        sent = b"\x01\x02\x03"
        self.assertEqual(strip_exact_echo(sent, sent + b"\xAA"), b"\xAA")
        with self.assertRaises(ValueError):
            strip_exact_echo(sent, b"\x00\x02\x03")


if __name__ == "__main__":
    unittest.main()
