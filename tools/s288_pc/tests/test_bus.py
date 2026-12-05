# SPDX-License-Identifier: MIT
"""假串口半双工往返：发 20 → 丢回显 → 读 26。"""

from __future__ import annotations

import unittest

from s288_pc.bus import FakeSerial, S288Bus
from s288_pc.codec import MODE_FOC, build_control
from s288_pc.tests.test_codec import make_feedback_frame


class TestBus(unittest.TestCase):
    def test_transact_discards_echo_and_parses_feedback(self) -> None:
        ser = FakeSerial()
        cmd = build_control(2, MODE_FOC, True, 0.0, 0.0, 0.0, 0.0, 0.0)
        fbk_frame = make_feedback_frame(2, pos_rad=0.01)
        ser.queue_response(fbk_frame)

        bus = S288Bus(ser, response_timeout_s=0.2)
        fbk = bus.transact(cmd)
        self.assertIsNotNone(fbk)
        assert fbk is not None
        self.assertEqual(fbk.id, 2)
        self.assertAlmostEqual(fbk.output_pos, 0.01, places=3)
        self.assertEqual(ser.written, [cmd])
        self.assertEqual(ser.in_waiting, 0)

    def test_ping_no_response(self) -> None:
        ser = FakeSerial()
        # 仅回显，无反馈
        bus = S288Bus(ser, response_timeout_s=0.02)
        self.assertIsNone(bus.ping(1))

    def test_scan_like_loop(self) -> None:
        ser = FakeSerial()
        # ID 0 在线，其余无反馈帧
        ser.queue_response(make_feedback_frame(0))
        bus = S288Bus(ser, response_timeout_s=0.05)
        online = []
        for sid in range(0, 3):
            if sid == 0:
                # 每次 write 都会弹一个 response；仅第一轮有
                pass
            fbk = bus.ping(sid)
            if fbk is not None and fbk.id == sid:
                online.append(sid)
        self.assertEqual(online, [0])


class TestCliDryRun(unittest.TestCase):
    def test_move_dry_run_no_serial(self) -> None:
        from s288_pc.cli import main

        rc = main(["move", "--id", "1", "--pos-deg", "5"])
        self.assertEqual(rc, 0)


if __name__ == "__main__":
    unittest.main()
