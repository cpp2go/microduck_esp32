# STM32F405 网关固件

ESP32-P4 负责视觉 / 语音 / 策略；本固件跑在 **STM32F405** 上，驱动宇树 S288、ICM-42688、VL53，经 UART 与 P4 交换控制与反馈。

协议权威说明见 Project：`docs/f405-gateway-protocol.md`；P4 侧接口见仓库 `docs/f405-gateway.md` 与 `components/f405_gateway/`。

## 接线

| 功能 | F405 引脚 | 说明 |
|------|-----------|------|
| S288 单线半双工 | USART1 **PA9** | 经 74LVC125（3.3 V）开漏/缓冲接 SIGNAL；总线 5 V 上拉；6 Mbps 8N1 |
| 对 P4 UART | USART2 **PA2 TX / PA3 RX** | 与 P4 交叉、共地；建议先 **115200**，目标 921600 |
| ICM-42688 | SPI1 PA5/PA6/PA7，CS **PA4** | 3.3 V |
| VL53 | I2C1 **PB6/PB7** | XSHUT 任意 GPIO |
| S288 电源 | 独立 6.4–12.6 V（推荐 12.6 V） | 与逻辑地单点汇合 |

关节 ID：slot 0…14 → S288 id 0…14；零位见源码 `F405_DEFAULT_POSITION`。

## 时序与安全

- 控制环 **50 Hz**（20 ms）：收 P4 下行 `0x01` → 更新 15 路 S288 → 回上行 `0x81`（IMU + 测距 + 关节）。
- S288：发 20 B 后**丢弃回显**，再收 26 B（协议同宇树 digital_servo）。
- **>40 ms** 无新下行 → `mode=LOCK` / kp·kd·tor=0 安全停。

帧：`AA 55` + `len` + `seq` + `cmd` + payload + CRC16-CCITT（初值 `0xFFFF`，poly `0x1021`，覆盖 `len`…payload）。

## 目录

```
firmware/f405_gateway/
├── README.md
├── Makefile                 # make test（主机）
├── include/                 # board / proto / s288 / imu·vl53 桩 / gateway
├── src/                     # 实现 + board_hal_host / board_hal_stm32
├── host_test/               # 编解码单测
└── CubeMX/README.md         # 如何生成 F405 Cube 工程并接入
```

## 编译（主机联调，无需 ARM 工具链）

```bash
cd firmware/f405_gateway
make test
```

会跑：`f405_proto_test`、`s288_codec_test`、以及 `host_smoke`（5 拍空转）。

## 真机固件

1. 按 `CubeMX/README.md` 新建 **STM32F405** 工程（不要直接用官方 F413 例程工程）。
2. 半双工 USART1 参考 [unitreerobotics/digital_servo](https://github.com/unitreerobotics/digital_servo) 的 `HAL_HalfDuplex_Init`。
3. 定义 `F405_USE_STM32_HAL`，编入 `src/*.c`（用 `board_hal_stm32.c`，不要 `board_hal_host.c`）。
4. 若已安装 `arm-none-eabi-gcc` 并放置 HAL：`make firmware` 会检查路径（完整链接脚本需 Cube 工程提供）。

## 已知缺口

| 项 | 状态 |
|----|------|
| P4 UART 编解码 + RX 状态机 | 已实现，可 host 测 |
| S288 编解码 + 半双工收发/回显丢弃 | 已实现（真机依赖 HAL） |
| 50 Hz 环 + 40 ms 安全停 | 已实现 |
| ICM-42688 SPI | **驱动桩**（上行字段保留为零 / 无效） |
| VL53 I2C | **驱动桩**（`range_mm=0xFFFF`） |
| 完整 Cube/HAL/启动文件入库 | **未纳入**（体积大；见 CubeMX 说明） |
| 实机 6 Mbps 波特率误差标定 | 待板级验证 |
| 关节反馈温度等扩展字段细调 | 已从反馈取 temp；传感器绕组温度未上报 |

非目标：SPI bitstream S288；P4 直连舵机/IMU/ToF。
