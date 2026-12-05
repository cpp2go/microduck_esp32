# F405 串口网关（P4 侧）

ESP32-P4 经 UART 与 **STM32F405** 交换控制/反馈：F405 负责 ICM-42688、VL53 与宇树 S288；P4 负责视觉、语音与 INT8 策略。本仓 **P4 接口骨架**在 `components/f405_gateway`；**F405 固件骨架**在 `firmware/f405_gateway/`（Makefile + 协议/S288/对 P4 UART，见该目录 README）。

完整字段与接线见 Project 协议说明；此处摘要并对齐本仓 API。

## 接线（摘要）

| 端 | 信号 |
|----|------|
| F405 USART2 | PA2 TX / PA3 RX |
| P4 | TX→F405 RX，RX←F405 TX，共地 |
| 波特率 | 默认 **115200**（Kconfig 可改；目标 921600） |

S288 / ICM / VL53 只挂在 F405，不经本口直连 P4。PC 调舵机仍走 CH347，不经此口。

## 帧格式

小端。头：`AA 55` + `len` (u16) + `seq` (u8) + `cmd` (u8) + payload + `crc16`。

- **CRC16-CCITT**：初值 `0xFFFF`，多项式 `0x1021`，覆盖从 `len` 到 payload 末（不含 CRC）。
- `len` = 从 `seq` 到 payload 末的字节数。

### 下行 `cmd = 0x01`（关节目标）

15 关节 × 8 B：`pos` i16（rad×1000）、`kp`/`kd` u16（×100）、`tor` i16（N·m×1000）。payload 120 B。

### 上行 `cmd = 0x81`（状态）

`ts_ms` u32；`ax,ay,az` / `gx,gy,gz` i16（m/s² 或 rad/s ×1000）；`range_mm` u16（`0xFFFF`=无效）；15 关节反馈（pos/vel/tor i16 ×1000，temp i8，flags u8）。

控制环 **50 Hz**。超过约 **40 ms** 无上行则 P4 触发超时钩子并下发安全停（kp/kd/tor=0）。

关节 slot 0…14 → S288 id 0…14，零位见 `MICRODUCK_DEFAULT_POSITION`。

## 本仓模块

| 文件 | 作用 |
|------|------|
| `components/f405_gateway/src/f405_proto.c` | pack/unpack、CRC、RX 状态机（可 host 测） |
| `components/f405_gateway/src/f405_gateway.c` | UART 收发、填 obs/关节镜像、超时钩子 |
| menuconfig → **Microduck F405 UART gateway** | 使能、UART 口/波特率/引脚、超时、默认 Kp/Kd |

使能 `MICRODUCK_F405_GATEWAY_ENABLE` 且 `MICRODUCK_F405_USE_IN_LOOP` 时，50 Hz `PolicyTask` 优先用网关 IMU/本体感觉并发目标；否则仍走本地 ICM SPI + `servo_bus`。勿与本地舵机总线共用同一 UART。

Shell：`servo f405` 查看链路计数与最近状态。

## 主机测试

```bash
sh host_test/run.sh          # 含 f405_proto
# 或单独：
g++ -std=c++20 -O2 -Wall -Wextra \
  components/f405_gateway/src/f405_proto.c \
  host_test/f405_proto_test.cpp \
  -I components/f405_gateway/include -I common/include \
  -o /tmp/microduck_f405_proto_test && /tmp/microduck_f405_proto_test
```

## 非目标

- 不把 P4 直连 S288 / ICM / VL53 作为主路径。
- 不恢复/推进 SPI 比特流 S288 作为主路径。
