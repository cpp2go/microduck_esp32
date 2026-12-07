# microduck_esp32（中文）

[English README](README.md)

嵌入式 Microduck：**ESP32-P4**（视觉 / 语音 / 板端策略）+ **STM32F405** 网关（S288 / IMU / 测距）+ **ESP32-C5** 无线；训练在 Linux。

| 位置 | 职责 |
|------|------|
| Linux [`microduck_rl`](../microduck_rl) | 训练、ONNX 导出、bake（仅此） |
| **ESP32-P4**（本工程） | 50 Hz INT8 策略、ES8311+NS4150B、视觉总线、F405 UART 客户端 |
| **STM32F405** 网关 | 宇树 S288、ICM-42688、VL53；经 UART 打包状态给 P4 |
| **ESP32-C5** [`c5_wireless/`](c5_wireless/) | esp_hosted SDIO 从机、WiFi/遥控 → P4 `cmd_bus`（不写策略） |

观测/控制契约对齐原版 [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck)（61D / 14D / 50 Hz）；硬件为 F405 上的 S288 + ICM-42688，不是 XL330 / `imu_to_dxl`。

## 协议与文档

| 主题 | 位置 |
|------|------|
| P4 ↔ F405 UART 网关 | [docs/f405-gateway.md](docs/f405-gateway.md) |
| F405 固件骨架 | [firmware/f405_gateway/](firmware/f405_gateway/) |
| S288 PC 调试工具（CH347） | [`tools/s288_pc/`](tools/s288_pc/) · [docs/unitree-s288-pc-tool.md](docs/unitree-s288-pc-tool.md) |
| 架构 / 音频 / ToF·语音 / 缺口 | [docs/architecture.md](docs/architecture.md) · [docs/es8311-audio.md](docs/es8311-audio.md) · [docs/tof-voice-control.md](docs/tof-voice-control.md) · [docs/gap-audit-vs-original.md](docs/gap-audit-vs-original.md) |

半双工建议：经 **74LVC125**（3.3 V）缓冲；总线优先 **5 V 上拉**，若实测为 3.3 V 逻辑则改用匹配上拉。详见英文 README 与 F405 / PC 工具文档。

## P4 快速开始

```bash
idf.py set-target esp32p4
idf.py menuconfig   # 可选 F405 UART 网关、舵机/IMU 等
idf.py build flash monitor
```

使能 `MICRODUCK_F405_GATEWAY_ENABLE` 时，50 Hz 环优先走网关 IMU/本体感觉与关节目标。Shell：`servo f405` · `policy …` · `sound …` · `vision …` · `tof …` · `voice …`。

**上电先** `policy test`，并在支架上确认 `servo off` 可用，再着地。
