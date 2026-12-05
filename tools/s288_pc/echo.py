# SPDX-License-Identifier: MIT
"""半双工 TX 回显丢弃（纯函数）。

CH347 → 74LVC125 开漏发总线时，RX 会先看到已发字节的回显。
发送 N 字节后应先丢弃与已发内容一致的 N 字节，再读取舵机应答。
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class EchoDiscardResult:
    """回显剥离结果。"""

    remaining: bytes
    matched: int
    ok: bool


def discard_tx_echo(sent: bytes | bytearray, received: bytes | bytearray) -> EchoDiscardResult:
    """从 received 前缀剥离与 sent 一致的回显。

    - 若 received 前缀完整等于 sent：ok=True，remaining 为之后字节。
    - 若前缀部分匹配但长度不足：ok=False，matched 为已对齐长度，remaining 为空。
    - 若首字节即不匹配：ok=False，matched=0，remaining 保持原样（留给上层重同步）。
    """
    tx = bytes(sent)
    rx = bytes(received)
    n = len(tx)
    if n == 0:
        return EchoDiscardResult(remaining=rx, matched=0, ok=True)

    match = 0
    while match < n and match < len(rx) and rx[match] == tx[match]:
        match += 1

    if match == n:
        return EchoDiscardResult(remaining=rx[n:], matched=n, ok=True)
    if match == len(rx):
        # 回显尚未收齐
        return EchoDiscardResult(remaining=b"", matched=match, ok=False)
    # 前缀错位：不吞掉任何字节，便于上层扫描真实反馈头
    return EchoDiscardResult(remaining=rx, matched=0, ok=False)


def strip_exact_echo(sent: bytes | bytearray, received: bytes | bytearray) -> bytes:
    """便捷封装：完整匹配则返回剩余，否则抛 ValueError。"""
    result = discard_tx_echo(sent, received)
    if not result.ok:
        raise ValueError(
            f"TX 回显不匹配：期望 {len(sent)} 字节前缀一致，实际匹配 {result.matched}"
        )
    return result.remaining
