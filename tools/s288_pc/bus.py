# SPDX-License-Identifier: MIT
"""S288 串口会话：发指令 → 丢 TX 回显 → 读反馈。"""

from __future__ import annotations

import time
from typing import Optional, Protocol

from .codec import (
    CMD_LEN,
    FBK_LEN,
    ID_BROADCAST,
    Feedback,
    build_control,
    find_feedback_frame,
    parse_feedback,
)
from .echo import discard_tx_echo


class SerialLike(Protocol):
    """pyserial.Serial 与假串口共用的最小接口。"""

    def write(self, data: bytes) -> int: ...

    def read(self, size: int = 1) -> bytes: ...

    def reset_input_buffer(self) -> None: ...

    @property
    def in_waiting(self) -> int: ...


class FakeSerial:
    """单测用假串口：写入内容立即回显到 RX，并可排队应答字节。"""

    def __init__(self) -> None:
        self._rx = bytearray()
        self._written: list[bytes] = []
        self._response_queue: list[bytes] = []

    def queue_response(self, data: bytes) -> None:
        self._response_queue.append(bytes(data))

    def write(self, data: bytes) -> int:
        payload = bytes(data)
        self._written.append(payload)
        # 开漏/总线回显：RX 先看到 TX
        self._rx.extend(payload)
        if self._response_queue:
            self._rx.extend(self._response_queue.pop(0))
        return len(payload)

    def read(self, size: int = 1) -> bytes:
        if size <= 0:
            return b""
        chunk = bytes(self._rx[:size])
        del self._rx[:size]
        return chunk

    def reset_input_buffer(self) -> None:
        self._rx.clear()

    @property
    def in_waiting(self) -> int:
        return len(self._rx)

    @property
    def written(self) -> list[bytes]:
        return list(self._written)


class S288Bus:
    """半双工会话：20 B 指令 → 丢 20 B 回显 → 读 26 B 反馈。"""

    def __init__(
        self,
        ser: SerialLike,
        *,
        response_timeout_s: float = 0.05,
        inter_byte_timeout_s: float = 0.01,
    ) -> None:
        self.ser = ser
        self.response_timeout_s = response_timeout_s
        self.inter_byte_timeout_s = inter_byte_timeout_s

    def _read_exact(self, n: int, timeout_s: float) -> bytes:
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < n and time.monotonic() < deadline:
            need = n - len(buf)
            waiting = self.ser.in_waiting
            chunk = self.ser.read(need if waiting <= 0 else min(need, waiting))
            if chunk:
                buf.extend(chunk)
            else:
                time.sleep(0.0005)
        return bytes(buf)

    def transact(self, cmd: bytes, *, expect_feedback: bool = True) -> Optional[Feedback]:
        if len(cmd) != CMD_LEN:
            raise ValueError(f"指令长度应为 {CMD_LEN}，实际 {len(cmd)}")
        self.ser.reset_input_buffer()
        self.ser.write(cmd)

        # 半双工：先收齐并丢弃与已发一致的回显
        echo_deadline = time.monotonic() + self.response_timeout_s
        echo_buf = bytearray()
        while len(echo_buf) < CMD_LEN and time.monotonic() < echo_deadline:
            echo_buf.extend(self._read_exact(CMD_LEN - len(echo_buf), self.inter_byte_timeout_s))
        discarded = discard_tx_echo(cmd, echo_buf)
        if not discarded.ok:
            # 回显未对齐时仍尝试在剩余数据里找反馈
            leftover = discarded.remaining
        else:
            leftover = discarded.remaining

        if not expect_feedback:
            return None

        # 广播无应答
        if (cmd[2] & 0x0F) == ID_BROADCAST:
            return None

        fbk_buf = bytearray(leftover)
        fbk_deadline = time.monotonic() + self.response_timeout_s
        while len(fbk_buf) < FBK_LEN and time.monotonic() < fbk_deadline:
            fbk_buf.extend(self._read_exact(FBK_LEN - len(fbk_buf), self.inter_byte_timeout_s))

        parsed = parse_feedback(fbk_buf)
        if parsed is not None:
            return parsed
        found = find_feedback_frame(fbk_buf)
        if found is None:
            return None
        return found[1]

    def ping(
        self,
        servo_id: int,
        *,
        goal_rad: float = 0.0,
        kp: float = 0.0,
        kd: float = 0.0,
    ) -> Optional[Feedback]:
        cmd = build_control(servo_id, 1, True, 0.0, 0.0, goal_rad, kp, kd)
        return self.transact(cmd)

    def move(
        self,
        servo_id: int,
        goal_rad: float,
        *,
        kp: float,
        kd: float,
        mode: int = 1,
        timeout: bool = True,
    ) -> Optional[Feedback]:
        cmd = build_control(servo_id, mode, timeout, 0.0, 0.0, goal_rad, kp, kd)
        return self.transact(cmd)
