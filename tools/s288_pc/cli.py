# SPDX-License-Identifier: MIT
"""Unitree S288 PC 调试 CLI（CH347 / pyserial）。"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Optional

from .bus import S288Bus
from .codec import (
    CMD_LEN,
    FBK_LEN,
    ID_BROADCAST,
    ID_MAX,
    ID_MIN,
    MODE_FOC,
    MODE_LOCK,
    Feedback,
    build_control,
    hex_dump,
    parse_feedback,
)

# 保守默认限幅（输出轴）；仅在 --yes 时真正下发。
DEFAULT_KP = 1.0
DEFAULT_KD = 0.1
DEFAULT_POS_LIMIT_RAD = 0.35  # ≈20°
DEFAULT_BAUD = 6_000_000


def _open_serial(port: str, baud: int):
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise SystemExit(
            "缺少依赖 pyserial。请执行: python3 -m pip install pyserial"
        ) from exc
    ser = serial.Serial(
        port=port,
        baudrate=baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
        write_timeout=0.2,
    )
    return ser


def _format_fbk(fbk: Feedback) -> str:
    deg = math.degrees(fbk.output_pos)
    return (
        f"id={fbk.id} mode={fbk.mode} timeout={int(fbk.timeout)} "
        f"pos={fbk.output_pos:+.4f} rad ({deg:+.2f}°) "
        f"spd={fbk.output_spd:+.4f} rad/s tor={fbk.output_tor:+.4f} N·m"
    )


def _parse_hex_bytes(text: str) -> bytes:
    cleaned = text.replace(",", " ").replace("0x", " ").replace("0X", " ")
    parts = [p for p in cleaned.split() if p]
    if not parts and text.strip():
        # 连续十六进制：FEEE...
        hexstr = "".join(ch for ch in text if ch.isalnum())
        if len(hexstr) % 2 != 0:
            raise ValueError("十六进制长度必须为偶数")
        return bytes.fromhex(hexstr)
    return bytes(int(p, 16) for p in parts)


def cmd_scan(args: argparse.Namespace) -> int:
    ser = _open_serial(args.port, args.baud)
    try:
        bus = S288Bus(ser, response_timeout_s=args.timeout)
        found = []
        for sid in range(ID_MIN, ID_MAX + 1):
            fbk = bus.ping(sid)
            if fbk is not None and fbk.id == sid:
                found.append(sid)
                print(f"[OK] ID {sid}: {_format_fbk(fbk)}")
            else:
                print(f"[--] ID {sid}: 无应答")
        print(f"扫描完成：发现 {len(found)} 个 → {found}")
        return 0 if found else 2
    finally:
        ser.close()


def cmd_read(args: argparse.Namespace) -> int:
    ser = _open_serial(args.port, args.baud)
    try:
        bus = S288Bus(ser, response_timeout_s=args.timeout)
        fbk = bus.ping(args.id, kp=0.0, kd=0.0)
        if fbk is None:
            print(f"ID {args.id}: 无有效反馈", file=sys.stderr)
            return 1
        print(_format_fbk(fbk))
        return 0
    finally:
        ser.close()


def _resolve_goal_rad(args: argparse.Namespace) -> float:
    if args.pos_rad is not None and args.pos_deg is not None:
        raise SystemExit("请只指定 --pos-rad 或 --pos-deg 之一")
    if args.pos_rad is not None:
        return float(args.pos_rad)
    if args.pos_deg is not None:
        return math.radians(float(args.pos_deg))
    raise SystemExit("move 需要 --pos-rad 或 --pos-deg")


def cmd_move(args: argparse.Namespace) -> int:
    goal = _resolve_goal_rad(args)
    limit = float(args.pos_limit)
    if abs(goal) > limit:
        raise SystemExit(
            f"目标位置 {goal:.4f} rad 超出保守限幅 ±{limit} rad；"
            f"可用 --pos-limit 调整（仍建议小角度实测）"
        )
    kp = float(args.kp)
    kd = float(args.kd)
    mode = MODE_LOCK if args.lock else MODE_FOC
    cmd = build_control(args.id, mode, True, 0.0, 0.0, goal, kp, kd)
    print(f"指令帧 ({CMD_LEN} B): {hex_dump(cmd)}")
    print(
        f"参数: id={args.id} mode={'LOCK' if mode == MODE_LOCK else 'FOC'} "
        f"goal={goal:+.4f} rad kp={kp} kd={kd}"
    )

    if not args.yes:
        print("默认 --dry-run：未发送。确认安全后加 --yes 真正下发。")
        return 0

    ser = _open_serial(args.port, args.baud)
    try:
        bus = S288Bus(ser, response_timeout_s=args.timeout)
        fbk = bus.transact(cmd)
        if fbk is None:
            print("已发送，但未收到有效反馈", file=sys.stderr)
            return 1
        print(f"反馈: {_format_fbk(fbk)}")
        return 0
    finally:
        ser.close()


def cmd_raw(args: argparse.Namespace) -> int:
    payload = _parse_hex_bytes(args.hex)
    print(f"发送 ({len(payload)} B): {hex_dump(payload)}")
    ser = _open_serial(args.port, args.baud)
    try:
        bus = S288Bus(ser, response_timeout_s=args.timeout)
        if args.no_echo_strip:
            ser.reset_input_buffer()
            ser.write(payload)
            raw = bus._read_exact(args.read_len, args.timeout)  # noqa: SLF001
            print(f"原始接收 ({len(raw)} B): {hex_dump(raw)}")
            return 0

        # 通用：写完后先按发送长度丢回显，再读剩余
        ser.reset_input_buffer()
        ser.write(payload)
        echo = bus._read_exact(len(payload), args.timeout)  # noqa: SLF001
        from .echo import discard_tx_echo

        stripped = discard_tx_echo(payload, echo)
        if not stripped.ok:
            print(
                f"警告: 回显匹配 {stripped.matched}/{len(payload)}，"
                f"剩余缓冲 {hex_dump(stripped.remaining)}",
                file=sys.stderr,
            )
        leftover = bytearray(stripped.remaining)
        need = max(0, args.read_len - len(leftover))
        if need:
            leftover.extend(bus._read_exact(need, args.timeout))  # noqa: SLF001
        raw = bytes(leftover)
        print(f"去回显后 ({len(raw)} B): {hex_dump(raw)}")
        if len(raw) >= FBK_LEN:
            fbk = parse_feedback(raw[:FBK_LEN])
            if fbk:
                print(f"解码: {_format_fbk(fbk)}")
        return 0
    finally:
        ser.close()


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="s288_pc",
        description="Unitree S288 PC 调试工具（CH347 UART @ 6 Mbps，半双工丢回显）",
    )
    p.add_argument("--port", "-p", help="串口设备，如 /dev/ttyACM0 或 COM3")
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="波特率（默认 6000000）")
    p.add_argument("--timeout", type=float, default=0.05, help="应答超时秒（默认 0.05）")

    sub = p.add_subparsers(dest="cmd", required=True)

    scan = sub.add_parser("scan", help="轮询 ID 0–14 探测在线舵机")
    scan.set_defaults(func=cmd_scan)

    rd = sub.add_parser("read", help="读单个 ID 反馈并解码")
    rd.add_argument("--id", type=int, required=True, choices=range(ID_MIN, ID_MAX + 1))
    rd.set_defaults(func=cmd_read)

    mv = sub.add_parser("move", help="按角度/位置发送指令（默认 dry-run）")
    mv.add_argument("--id", type=int, required=True, choices=range(ID_MIN, ID_BROADCAST + 1))
    g = mv.add_mutually_exclusive_group(required=True)
    g.add_argument("--pos-rad", type=float, help="目标位置（输出轴 rad）")
    g.add_argument("--pos-deg", type=float, help="目标位置（输出轴 deg）")
    mv.add_argument("--kp", type=float, default=DEFAULT_KP, help=f"Kp 默认 {DEFAULT_KP}")
    mv.add_argument("--kd", type=float, default=DEFAULT_KD, help=f"Kd 默认 {DEFAULT_KD}")
    mv.add_argument(
        "--pos-limit",
        type=float,
        default=DEFAULT_POS_LIMIT_RAD,
        help=f"绝对位置限幅 rad（默认 {DEFAULT_POS_LIMIT_RAD}）",
    )
    mv.add_argument("--lock", action="store_true", help="使用 LOCK 模式（mode=0）")
    mv.add_argument(
        "--yes",
        action="store_true",
        help="真正发送；缺省为 dry-run 仅打印帧",
    )
    mv.set_defaults(func=cmd_move)

    raw = sub.add_parser("raw", help="发送十六进制并打印回复")
    raw.add_argument("hex", help="十六进制字节，如 'FE EE 90 00 ...' 或 FEEE...")
    raw.add_argument(
        "--read-len",
        type=int,
        default=FBK_LEN,
        help=f"去回显后期望读取字节数（默认 {FBK_LEN}）",
    )
    raw.add_argument(
        "--no-echo-strip",
        action="store_true",
        help="不丢弃 TX 回显（调试用）",
    )
    raw.set_defaults(func=cmd_raw)

    return p


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.cmd != "move" or args.yes:
        if not args.port:
            parser.error("硬件子命令需要 --port")
    elif args.cmd == "move" and not args.yes:
        # dry-run 可不接串口
        pass
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
