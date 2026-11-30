# Unitree S288 舵机支持

对照飞特 1910（FT-SCS）新增可选后端：**宇树 Unitree S288 / J288**。控制契约不变：61D obs / 14D act / 50 Hz / P4 INT8。IMU 与音频选型不动。

## 协议差异（相对飞特 STS）

| | 飞特 1910 STS | Unitree S288 |
|--|---------------|--------------|
| 物理层 | 半双工 TTL | 1-Wire 半双工（单总线） |
| 波特率 | 默认 1 Mbps | **固定 6 Mbps（8N1）** |
| 帧 | `FF FF` + checksum | 控制 20 B / 反馈 26 B + **CRC-32** |
| 头 | — | 命令 `FE EE`，反馈 `FC EE` |
| 多机 | SyncRead `0x82` / SyncWrite `0x83` | **无 Sync***；逐 ID 请求–响应 |
| 位置 | 4096/圈编码器 | 转子 raw → 输出轴 rad（减速比 ≈288.35） |
| ID | 常用 10–34（本仓 alpha 表） | **0–14**（15=广播无应答） |

协议帧格式参考：[unitreerobotics/digital_servo specs/protocol.md](https://github.com/unitreerobotics/digital_servo/blob/main/specs/protocol.md)。

## 为什么采用 SPI 比特流模式

ESP32-P4 的硬件 UART 波特率上限为 **5 Mbps**（ESP-IDF `esp32p4` `soc_caps.h`：`SOC_UART_BITRATE_MAX = 5000000`），无法直接用硬件 UART 输出 6 Mbps。

因此在选择 Unitree S288 后端时，默认传输方式为 **SPI 比特流模式**（`MICRODUCK_SERVO_S288_TRANSPORT_SPI`）：

- **发送（TX）**：将 20 字节命令帧的每个字节编码为 10 位 8N1 帧（起始位 `0`、8 位数据 LSB 先发、停止位 `1`），每位按过采样倍数重复（默认 4x，即 SPI 时钟 24 MHz），通过 SPI 主机 MOSI 输出 6 Mbps 波形；命令前补 1 字节高电平前导，空闲保持高电平。
- **接收（RX）**：发完指令后保持 MOSI 空闲高电平继续出 SPI 时钟，同时通过 MISO 采样整个收包窗口。发送期间 MISO 回读到的自身发送内容会被丢弃（配方向脚时在 TX 阶段不采集 RX，未配方向脚时跳过 TX 对应的前导采样点）。
- **解码与重同步**：硬件无关模块 `ut_s288_spi_bitstream.c` 在过采样数据流中检测起始位下降沿、在位中心采样解出字节，搜索 `FC EE` 帧头，收满 26 字节后调用现有 `ut_s288_parse_feedback` 校验 CRC-32 与舵机 ID；头/CRC/ID 校验失败时继续向后重新同步。
- **保留硬件 UART 模式**：`MICRODUCK_SERVO_S288_TRANSPORT_UART` 保留原有 `driver/uart.h` 实现，默认波特率仍为 `6000000`；但在 ESP32-P4 上超过 5 Mbps 会初始化失败。

## menuconfig 切换

`Component config` → **Microduck servo bus**：

1. **Servo bus protocol** → `Unitree S288 / J288`（或保持 `Feetech 1910`）
2. **Unitree S288 transport** → 默认 `SPI bitstream`（可选切回 `Hardware UART`）
3. **Baud rate** → S288 默认 `6000000`（Feetech 默认 `1000000`；未改动默认波特率）
4. **SPI 比特流参数**（S288 + SPI 模式下）：
   - `S288 SPI host`：`1 = SPI2_HOST`、`2 = SPI3_HOST`（默认 `1`，避开 IMU 默认占用的 host 2）
   - `S288 SPI MOSI GPIO` / `MISO GPIO`（默认 20 / 19）、可选 `SCLK GPIO`（默认 `-1`，仅供示波器/逻辑分析仪调试）
   - `S288 SPI TX direction GPIO`（默认 `-1` 不用；接入三态缓冲器时配置对应 GPIO）与 `direction GPIO is active-low`（默认 `y`，低电平使能发送，对应 `74LVC1G125` 的 `/OE`）
   - `S288 SPI oversampling factor`：可选 `1x`（6 MHz）、`2x`（12 MHz）、`4x`（24 MHz，默认）、`8x`（48 MHz，超出 GPIO Matrix 40 MHz 建议上限，需走 SPI 原生 IOMUX 引脚；ESP32-P4 GP-SPI2 IOMUX 上限 80 MHz，初始化时会做频率上限检查）
   - `S288 SPI RX capture window (us)`：默认 `500` us（**仅为估计值**，见下方未验证项说明）
5. S288 控制增益：`Kp` / `Kd`（×1000，输出轴 N·m 单位）

`sdkconfig.defaults` 默认仍为 **Feetech**，避免误连 6 Mbps 总线。

## 推荐接线（SPI 比特流模式）与 ID

单线 1-Wire 半双工 6 Mbps 推荐通过高速三态缓冲器隔离发送与接收，避免推挽输出竞争：

```text
ESP32-P4 MOSI ──► 74LVC1G125 (#1) A ──► Y ──[33~100 Ω]──┬──► S288 1-Wire 信号线
ESP32-P4 DIR  ──► 74LVC1G125 (#1) /OE (默认低电平使能)    │
                                                         ├── 按需接上拉电阻到总线逻辑高电平
ESP32-P4 MISO ◄── (直连，或经 74LVC1G125 (#2) A→Y, /OE=GND) ┘
ESP32-P4 GND  ──────────────────────────────────────────────► S288 GND
```

接线要点：

- **发送通路**：ESP32 MOSI 经 `74LVC1G125` 的 `A` 到 `Y` 接单总线信号线，`/OE` 接 `S288 SPI TX direction GPIO`（默认低电平有效：发送时拉低使能输出，发完立即拉高进入高阻态释放总线）。
- **串联阻尼/保护电阻**：在 `74LVC1G125` 的 `Y` 输出端串入 **33 Ω 到 100 Ω** 电阻，用于抑制 6 Mbps 边沿振铃并在方向切换瞬间提供限流保护。
- **接收通路**：ESP32 MISO 可直接读取信号线，或经第二片常使能（`/OE` 接地）的 `74LVC1G125` 缓冲后接入 MISO（注意电平匹配，ESP32-P4 GPIO 非 5V 耐压）。
- **上拉电阻**：信号线按需加上拉电阻，在总线双方均释放（高阻态）时保持 UART 空闲高电平。
- **不使用方向 GPIO（`DIR = -1`）**：驱动会将 TX 波形与 RX 窗口合并为单次连续全双工 SPI 事务，并自动丢弃 TX 期间的 MISO 回读采样；该模式仅适用于外部硬件本身不会发生推挽冲突的接法或回环调试。
- **舵机 ID**：将 15 个关节按本仓 slot 顺序设为 ID **0..14**（左腿 → 头/嘴 → 右腿，与 `MICRODUCK_S288_JOINT_IDS` 一致）。飞特 alpha ID 表（20/21/…）**不能**直接用于 S288。

## 尚未验证的硬件与规格假设（重要）

**宇树 S288 / J288 官方硬件手册原文不在本仓库内**，以下关键电气与时序特性目前**均无手册确认、亦无实机或示波器/逻辑分析仪验证**：

1. **信号电平**：未确认 S288 1-Wire 信号线是 3.3 V TTL 还是 5 V TTL（以及对 3.3 V 高电平的输入阈值）。ESP32-P4 GPIO 为 3.3 V 电平，上电接线前必须先核实舵机实际信号电平，必要时加电平转换。
2. **舵机输出级结构**：未确认舵机在回传反馈时是推挽输出还是开漏输出，因此上拉电阻阻值与是否必需、以及未接三态隔离时的总线冲突风险均未验证。
3. **舵机应答延迟（turnaround delay）**：仓库中没有任何 S288 应答延迟数据。Kconfig 默认收包窗口 `500 us`（26 字节反馈帧在 6 Mbps 下的线上传输时间约 `43.3 us`）**仅为估计值**；同时 50 Hz 控制周期（20 ms）下逐关节串行查询 15 个舵机需结合实测延迟调小窗口，否则可能挤压控制周期。
4. **6 Mbps 实际通信稳定性**：SPI 比特流在 6 Mbps 下的实际波形质量、GPIO Matrix / IOMUX 抖动、TX→RX 方向切换延迟以及多舵机菊花链上的误码率，均未在实机上验证。

## 控制环

`servo_bus_poll` / `write_goals_rel` 对上层透明：S288 后端（`ut_s288_ping`、`configure`、`sync_read_pv`、`sync_write_goal_rad` 等）仅替换底层收发，不改变上层控制行为与观测布局。

## 验证

```bash
sh host_test/run.sh   # 含 ut_s288_codec 与 ut_s288_spi_bitstream
```

板端：`servo stats`；切换协议或传输方式后重新 `idf.py build flash`。
