# SPDX-License-Identifier: MIT
"""
Unitree S288 / J288 帧编解码（纯函数，无硬件依赖）。

与固件 components/servo_bus/ut_s288_codec.c 对齐，勿自行改表或缩放。
规范：https://github.com/unitreerobotics/digital_servo/blob/main/specs/protocol.md
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from typing import Optional

CMD_LEN = 20
FBK_LEN = 26
RATIO = 70070.0 / 243.0  # ≈ 288.35

MODE_LOCK = 0
MODE_FOC = 1

ID_MIN = 0
ID_MAX = 14
ID_BROADCAST = 15

# 与 ut_s288_codec.c 中 kCrc32Table 逐项一致（官方 servo_demo 同表）。
_CRC32_TABLE = (
    0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9,
    0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
    0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61,
    0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD,
    0x4C11DB70, 0x48D0C6C7, 0x4593E01E, 0x4152FDA9,
    0x5F15ADAC, 0x5BD4B01B, 0x569796C2, 0x52568B75,
    0x6A1936C8, 0x6ED82B7F, 0x639B0DA6, 0x675A1011,
    0x791D4014, 0x7DDC5DA3, 0x709F7B7A, 0x745E66CD,
    0x9823B6E0, 0x9CE2AB57, 0x91A18D8E, 0x95609039,
    0x8B27C03C, 0x8FE6DD8B, 0x82A5FB52, 0x8664E6E5,
    0xBE2B5B58, 0xBAEA46EF, 0xB7A96036, 0xB3687D81,
    0xAD2F2D84, 0xA9EE3033, 0xA4AD16EA, 0xA06C0B5D,
    0xD4326D90, 0xD0F37027, 0xDDB056FE, 0xD9714B49,
    0xC7361B4C, 0xC3F706FB, 0xCEB42022, 0xCA753D95,
    0xF23A8028, 0xF6FB9D9F, 0xFBB8BB46, 0xFF79A6F1,
    0xE13EF6F4, 0xE5FFEB43, 0xE8BCCD9A, 0xEC7DD02D,
    0x34867077, 0x30476DC0, 0x3D044B19, 0x39C556AE,
    0x278206AB, 0x23431B1C, 0x2E003DC5, 0x2AC12072,
    0x128E9DCF, 0x164F8078, 0x1B0CA6A1, 0x1FCDBB16,
    0x018AEB13, 0x054BF6A4, 0x0808D07D, 0x0CC9CDCA,
    0x7897AB07, 0x7C56B6B0, 0x71159069, 0x75D48DDE,
    0x6B93DDDB, 0x6F52C06C, 0x6211E6B5, 0x66D0FB02,
    0x5E9F46BF, 0x5A5E5B08, 0x571D7DD1, 0x53DC6066,
    0x4D9B3063, 0x495A2DD4, 0x44190B0D, 0x40D816BA,
    0xACA5C697, 0xA864DB20, 0xA527FDF9, 0xA1E6E04E,
    0xBFA1B04B, 0xBB60ADFC, 0xB6238B25, 0xB2E29692,
    0x8AAD2B2F, 0x8E6C3698, 0x832F1041, 0x87EE0DF6,
    0x99A95DF3, 0x9D684044, 0x902B669D, 0x94EA7B2A,
    0xE0B41DE7, 0xE4750050, 0xE9362689, 0xEDF73B3E,
    0xF3B06B3B, 0xF771768C, 0xFA325055, 0xFEF34DE2,
    0xC6BCF05F, 0xC27DEDE8, 0xCF3ECB31, 0xCBFFD686,
    0xD5B88683, 0xD1799B34, 0xDC3ABDED, 0xD8FBA05A,
    0x690CE0EE, 0x6DCDFD59, 0x608EDB80, 0x644FC637,
    0x7A089632, 0x7EC98B85, 0x738AAD5C, 0x774BB0EB,
    0x4F040D56, 0x4BC510E1, 0x46863638, 0x42472B8F,
    0x5C007B8A, 0x58C1663D, 0x558240E4, 0x51435D53,
    0x251D3B9E, 0x21DC2629, 0x2C9F00F0, 0x285E1D47,
    0x36194D42, 0x32D850F5, 0x3F9B762C, 0x3B5A6B9B,
    0x0315D626, 0x07D4CB91, 0x0A97ED48, 0x0E56F0FF,
    0x1011A0FA, 0x14D0BD4D, 0x19939B94, 0x1D528623,
    0xF12F560E, 0xF5EE4BB9, 0xF8AD6D60, 0xFC6C70D7,
    0xE22B20D2, 0xE6EA3D65, 0xEBA91BBC, 0xEF68060B,
    0xD727BBB6, 0xD3E6A601, 0xDEA580D8, 0xDA649D6F,
    0xC423CD6A, 0xC0E2D0DD, 0xCDA1F604, 0xC960EBB3,
    0xBD3E8D7E, 0xB9FF90C9, 0xB4BCB610, 0xB07DABA7,
    0xAE3AFBA2, 0xAAFBE615, 0xA7B8C0CC, 0xA379DD7B,
    0x9B3660C6, 0x9FF77D71, 0x92B45BA8, 0x9675461F,
    0x8832161A, 0x8CF30BAD, 0x81B02D74, 0x857130C3,
    0x5D8A9099, 0x594B8D2E, 0x5408ABF7, 0x50C9B640,
    0x4E8EE645, 0x4A4FFBF2, 0x470CDD2B, 0x43CDC09C,
    0x7B827D21, 0x7F436096, 0x7200464F, 0x76C15BF8,
    0x68860BFD, 0x6C47164A, 0x61043093, 0x65C52D24,
    0x119B4BE9, 0x155A565E, 0x18197087, 0x1CD86D30,
    0x029F3D35, 0x065E2082, 0x0B1D065B, 0x0FDC1BEC,
    0x3793A651, 0x3352BBE6, 0x3E119D3F, 0x3AD08088,
    0x2497D08D, 0x2056CD3A, 0x2D15EBE3, 0x29D4F654,
    0xC5A92679, 0xC1683BCE, 0xCC2B1D17, 0xC8EA00A0,
    0xD6AD50A5, 0xD26C4D12, 0xDF2F6BCB, 0xDBEE767C,
    0xE3A1CBC1, 0xE760D676, 0xEA23F0AF, 0xEEE2ED18,
    0xF0A5BD1D, 0xF464A0AA, 0xF9278673, 0xFDE69BC4,
    0x89B8FD09, 0x8D79E0BE, 0x803AC667, 0x84FBDBD0,
    0x9ABC8BD5, 0x9E7D9662, 0x933EB0BB, 0x97FFAD0C,
    0xAFB010B1, 0xAB710D06, 0xA6322BDF, 0xA2F33668,
    0xBCB4666D, 0xB8757BDA, 0xB5365D03, 0xB1F740B4,
)


def crc32(data: bytes | bytearray | memoryview) -> int:
    """Unitree 表驱动 CRC-32：仅处理完整 4 字节字，字内字节倒序喂入。"""
    crc = 0xFFFFFFFF
    i = 0
    n = len(data)
    while i + 3 < n:
        b0 = data[i + 3]
        b1 = data[i + 2]
        b2 = data[i + 1]
        b3 = data[i]
        crc = _CRC32_TABLE[(crc >> 24) ^ b0] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = _CRC32_TABLE[(crc >> 24) ^ b1] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = _CRC32_TABLE[(crc >> 24) ^ b2] ^ ((crc << 8) & 0xFFFFFFFF)
        crc = _CRC32_TABLE[(crc >> 24) ^ b3] ^ ((crc << 8) & 0xFFFFFFFF)
        i += 4
    return crc & 0xFFFFFFFF


def _clamp_i16(v: int) -> int:
    if v > 32767:
        return 32767
    if v < -32768:
        return -32768
    return v


def build_control(
    servo_id: int,
    mode: int,
    timeout: bool,
    output_tor: float,
    output_spd: float,
    output_pos: float,
    kp: float,
    kd: float,
) -> bytes:
    """构造 20 字节控制帧。位置/力矩/速度均为输出轴 SI 单位。"""
    sid = min(max(int(servo_id), 0), ID_BROADCAST)
    mode = 1 if int(mode) > 1 else (0 if int(mode) < 0 else int(mode))
    kp = 0.0 if kp < 0.0 else min(float(kp), 2128.523)
    kd = 0.0 if kd < 0.0 else min(float(kd), 21.285)
    output_tor = max(-36.909, min(36.908, float(output_tor)))
    output_spd = max(-278.901, min(278.901, float(output_spd)))
    output_pos = max(-1428.018, min(1428.018, float(output_pos)))

    mode_byte = (sid & 0x0F) | ((mode & 0x07) << 4) | ((1 if timeout else 0) << 7)
    tor = _clamp_i16(int(round(output_tor / RATIO * 256000.0)))
    spd = _clamp_i16(int(round(output_spd * RATIO * 2.560 / math.pi / 2.0)))
    pos = int(round(output_pos * RATIO * 32768.0 / math.pi / 2.0))
    # 保持有符号 32 位包装，与 C int32_t 一致
    pos = pos & 0xFFFFFFFF
    if pos >= 0x80000000:
        pos_signed = pos - 0x100000000
    else:
        pos_signed = pos
    k_pos = _clamp_i16(int(round(kp / (RATIO * RATIO) * 1280000.0)))
    k_spd = _clamp_i16(int(round(kd / (RATIO * RATIO) * 128000000.0)))

    head = bytes((0xFE, 0xEE, mode_byte, 0x00))
    body = struct.pack("<hhihh", tor, spd, pos_signed, k_pos, k_spd)
    assert len(head) + len(body) == 16
    payload = head + body
    crc = crc32(payload)
    return payload + struct.pack("<I", crc)


@dataclass(frozen=True)
class Feedback:
    id: int
    mode: int
    timeout: bool
    output_pos: float  # rad
    output_spd: float  # rad/s
    output_tor: float  # N·m


def parse_feedback(frame: bytes | bytearray | memoryview) -> Optional[Feedback]:
    """解析 26 字节反馈帧；头/CRC 不符返回 None。"""
    if len(frame) < FBK_LEN:
        return None
    data = bytes(frame[:FBK_LEN])
    if data[0] != 0xFC or data[1] != 0xEE:
        return None
    crc_rx = struct.unpack_from("<I", data, 22)[0]
    if crc_rx != crc32(data[2:22]):
        return None

    mode_byte = data[2]
    sid = mode_byte & 0x0F
    mode = (mode_byte >> 4) & 0x07
    timeout = bool((mode_byte >> 7) & 1)

    fbk = data[3:23]
    # 官方布局：temp,sensor,vol (3×i8), tor,spd (i16), pos (i32), ...
    torque = struct.unpack_from("<h", fbk, 3)[0]
    speed = struct.unpack_from("<h", fbk, 5)[0]
    pos = struct.unpack_from("<i", fbk, 7)[0]
    output_tor = (float(torque) / 256000.0) * RATIO
    output_spd = (float(speed) / 2.56) * 2.0 * math.pi / RATIO
    output_pos = 2.0 * math.pi * float(pos) / 32768.0 / RATIO
    return Feedback(
        id=sid,
        mode=mode,
        timeout=timeout,
        output_pos=output_pos,
        output_spd=output_spd,
        output_tor=output_tor,
    )


def find_feedback_frame(buf: bytes | bytearray) -> Optional[tuple[int, Feedback]]:
    """在缓冲中查找首个合法 FC EE 反馈帧，返回 (起始偏移, Feedback)。"""
    data = bytes(buf)
    for i in range(0, max(0, len(data) - FBK_LEN + 1)):
        if data[i] == 0xFC and data[i + 1] == 0xEE:
            fbk = parse_feedback(data[i : i + FBK_LEN])
            if fbk is not None:
                return i, fbk
    return None


def hex_dump(data: bytes | bytearray) -> str:
    return " ".join(f"{b:02X}" for b in data)
