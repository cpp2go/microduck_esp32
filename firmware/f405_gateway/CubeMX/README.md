# 用 CubeMX 生成 STM32F405 HAL 工程

官方宇树例程基于 **STM32F413**；本网关目标为 **STM32F405**（Cortex-M4 + FPU）。不要整仓拷贝 F413 工程，按下列引脚在 CubeMX 新建 F405 工程后，把本目录上级的 `src/` / `include/` 编入即可。

## 外设

| 外设 | 引脚 | 配置要点 |
|------|------|----------|
| USART1 | PA9 | **Half-Duplex**，6 000 000 8N1，AF7；接 74LVC125 → S288 SIGNAL |
| USART2 | PA2 TX / PA3 RX | 全双工，默认 115200（可升 921600）↔ ESP32-P4 |
| SPI1 | PA5/6/7 + PA4 CS | ICM-42688（驱动仍为桩） |
| I2C1 | PB6/PB7 | VL53（驱动仍为桩）；另选一 GPIO 作 XSHUT |

时钟：建议 SYSCLK 168 MHz（HSE+PLL），确认 USART1 在 APB2 上能分出 6 Mbps（误差 <2%）。

## 接入本仓源码

1. CubeMX 生成 Makefile 或 Keil/STM32CubeIDE 工程到本目录（可命名 `f405_gateway.ioc`）。
2. 将下列文件加入编译（排除 `board_hal_host.c`）：
   - `../src/f405_proto.c` `s288_codec.c` `s288_bus.c` `gateway.c`
   - `../src/imu_icm42688.c` `vl53.c` `board_hal_stm32.c`
   - 在 `main` 的 USER CODE 中调用 `gateway_init()`，循环内 `gateway_tick()`（或直接用 `../src/main.c` 替换演示主循环）。
3. 预处理器定义：`F405_USE_STM32_HAL`、`STM32F405xx`、`USE_HAL_DRIVER`。
4. 确保 `huart1` / `huart2` 与 `board_hal_stm32.c` 中 `extern` 一致；USART1 使用 `HAL_HalfDuplex_Init`（参考 [unitree digital_servo stm32](https://github.com/unitreerobotics/digital_servo/tree/main/stm32)）。

## 不做什么

- 不把整份 ST HAL / CMSIS 提交进 git（体积过大）。
- 不推进 SPI bitstream S288；总线主路径为 USART1 半双工。
