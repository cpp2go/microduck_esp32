# Unitree S288 PC 调试工具（CH347）

用 PC 经 **CH347** UART（pyserial 可打开的串口，**6000000 8N1**）直接调试 Unitree S288 / J288。协议帧布局、CRC-32、ID **0–14**（15=广播无应答）与固件 `components/servo_bus/ut_s288_codec.c`、[unitree-s288.md](unitree-s288.md) 一致，并对照官方 [digital_servo protocol](https://github.com/unitreerobotics/digital_servo/blob/main/specs/protocol.md) / servo_demo。

> **未在真实硬件上验证。** 本文接线与工具行为以台架实测为准；下文「待实测」项请先确认再带负载运动。

## 目录

```
tools/s288_pc/          Python 3，运行时仅依赖 pyserial
  codec.py              帧编解码 / CRC（纯函数）
  echo.py               TX 回显丢弃（纯函数）
  bus.py                发 20 → 丢 20 回显 → 读 26
  cli.py                scan / read / move / raw
  tests/                假串口 unittest（无硬件）
```

## 接线（文字版）

目标电平路径：**5 V 开漏总线** ↔ **3.3 V CH347**，用一片 **SN74LVC125ADR**（`VCC = 3.3 V`，输入 5 V 容忍）。

```
CH347T TXD ──► 74LVC125 门 A 的 /OE
                 该门 A 脚接 GND
                 Y 经 33–100 Ω 串联 ──► 总线（S288 信号线）
                                       │
                                       └── 1 kΩ 上拉到 5 V
                                       │
总线 ──► 74LVC125 门 B 输入（5 V 容忍）
           Y（3.3 V）──► CH347T RXD

GND 共地；舵机电源按厂家规范，勿与逻辑混淆。
```

含义：

- **发送**：TXD 拉低时打开缓冲门，Y 被拉向 GND → 总线被拉低；TXD 释放时门关断，总线被 1 kΩ 拉到 5 V。即 **开漏仿真**，**无需 DE/RE 方向脚**。
- **接收**：另一门把总线电平钳到 3.3 V 送给 RXD。
- **半双工回显**：发送时 RX 会看到与 TX 相同的字节；工具在读反馈前必须丢弃与已发内容一致的回显（指令 20 B → 先丢 20 B → 再读 26 B 反馈）。

## 安装与运行

```bash
python3 -m pip install -r tools/s288_pc/requirements.txt
# 在仓库根目录：
PYTHONPATH=tools python3 -m s288_pc --help
```

单测（假串口，无硬件）：

```bash
PYTHONPATH=tools python3 -m unittest discover -s tools/s288_pc/tests -v
```

## 使用示例

将 `/dev/ttyACM0` 换成本机 CH347 设备名（Windows 多为 `COMx`）。

```bash
# 轮询 ID 0–14
PYTHONPATH=tools python3 -m s288_pc -p /dev/ttyACM0 scan

# 读单个 ID 反馈并解码
PYTHONPATH=tools python3 -m s288_pc -p /dev/ttyACM0 read --id 3

# 默认 dry-run：只打印 20 B 指令帧，不发送
PYTHONPATH=tools python3 -m s288_pc move --id 3 --pos-deg 5 --kp 1 --kd 0.1

# 确认台架安全后真正下发（保守默认限幅约 ±0.35 rad）
PYTHONPATH=tools python3 -m s288_pc -p /dev/ttyACM0 move --id 3 --pos-deg 5 --yes

# 原始十六进制（自动丢回显后再打印）
PYTHONPATH=tools python3 -m s288_pc -p /dev/ttyACM0 raw "FE EE 90 00 00 00 00 00 00 00 00 00 ..."
```

`move` 默认 `kp=1.0`、`kd=0.1`、位置限幅 `±0.35 rad`；超出限幅拒绝发送。广播 ID 15 可组帧，但无反馈。

## 帧要点（核对用）

| | 命令 | 反馈 |
|--|------|------|
| 长度 | 20 B | 26 B |
| 头 | `FE EE` | `FC EE` |
| 校验 | CRC-32（表驱动，整 4 字节字） | 同上，覆盖字节 `[2..21]` |
| 波特率 | **固定 6 Mbps** 8N1 | 同左 |

探测/读反馈与固件 `ut_s288_ping` 类似：发 FOC 指令（可读时 Kp/Kd=0）并校验反馈 CRC 与 ID。

## 待实测清单

以下均**尚未在本仓库附带的台架上验证**，上电前请逐项确认：

1. S288 信号线是 **5 V 逻辑** 还是其他电平；与 1 kΩ 上拉到 5 V 是否匹配。
2. 舵机驱动形态是 **推挽还是开漏**；与 74LVC125 开漏仿真是否冲突（双推挽会争用总线）。
3. CH347 在 **6000000** 波特是否稳定；主机 USB/驱动延迟是否导致漏字节。
4. 发送后舵机 **应答延迟** 与最短超时（工具默认约 50 ms，可按需 `--timeout`）。
5. 回显是否 **逐字节完全一致**（长度 20）；若门延迟/毛刺导致错位，需示波器核对。
6. 多机共总线时 ID 冲突、广播（ID 15）行为。
7. 大角度 / 高 Kp 力矩与机械限位——`move` 保守限幅不能替代机械防护。

## 相关文档

- [unitree-s288.md](unitree-s288.md) — 固件侧 S288 后端与 menuconfig
- 官方协议：https://github.com/unitreerobotics/digital_servo/blob/main/specs/protocol.md
