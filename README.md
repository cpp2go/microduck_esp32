# microduck_esp32

[中文说明](README_CN.md)

Embedded Microduck stack: **ESP32-P4** (vision / voice / on-device policy) + **STM32F405** gateway (S288 / IMU / ranging) + **ESP32-C5** wireless, with training on Linux.

| Role | Where | Responsibility |
|------|--------|----------------|
| Train / bake | Linux [`microduck_rl`](../microduck_rl) | ONNX export and INT8 bake only |
| Vision, voice, policy | **ESP32-P4** (this repo) | 50 Hz INT8 policy, audio (ES8311+NS4150B), vision bus, F405 UART client |
| Actuators & sensors | **STM32F405** gateway | Unitree S288 bus, ICM-42688, VL53; packs status to P4 over UART |
| Wireless / RC | [`c5_wireless/`](c5_wireless/) | esp_hosted SDIO slave → P4 `cmd_bus` (no policy) |

Observation / control contract aligns with [pollen-robotics/microduck](https://github.com/pollen-robotics/microduck) (`robotd` + `duck-control`): **61D obs / 14D action / 50 Hz**. Hardware differs (S288 + ICM-42688 via F405, not XL330 / `imu_to_dxl`).

```
Linux (microduck_rl) ── bake INT8 weights ──► ESP32-P4
                                              │ 50 Hz policy, vision, voice
                         UART (AA55 frames)   │
ESP32-C5 (SDIO) ── cmd ──► P4 ◄──────────────► STM32F405
                                              │ S288 @ 6 Mbps, ICM-42688, VL53
```

When `MICRODUCK_F405_GATEWAY_ENABLE` is on, the 50 Hz loop prefers gateway IMU / proprioception and joint targets. Legacy on-P4 Feetech / local ICM paths remain available via menuconfig for bring-up.

## Protocol & firmware docs

| Topic | Location |
|-------|----------|
| P4 ↔ F405 UART gateway (API, framing, shell) | [docs/f405-gateway.md](docs/f405-gateway.md) |
| F405 firmware skeleton (pins, 50 Hz loop, host tests) | [firmware/f405_gateway/](firmware/f405_gateway/) · [firmware/f405_gateway/README.md](firmware/f405_gateway/README.md) |
| P4 gateway component | `components/f405_gateway/` |
| Architecture / audio / ToF+voice / gap audit (Chinese) | [docs/architecture.md](docs/architecture.md) · [docs/es8311-audio.md](docs/es8311-audio.md) · [docs/tof-voice-control.md](docs/tof-voice-control.md) · [docs/gap-audit-vs-original.md](docs/gap-audit-vs-original.md) |

Frame sketch: little-endian `AA 55` + `len` + `seq` + `cmd` + payload + CRC16-CCITT. Downlink `0x01` = joint targets; uplink `0x81` = IMU + range + joint feedback. Link timeout ~40 ms → safe stop.

## PC tool (Unitree S288)

Debug S288 / J288 from a PC over **CH347** UART (**6 Mbps 8N1**, pyserial) — not via the F405↔P4 link.

- Code: [`tools/s288_pc/`](tools/s288_pc/)
- Guide (Chinese): [docs/unitree-s288-pc-tool.md](docs/unitree-s288-pc-tool.md)
- Firmware S288 notes (Chinese): [docs/unitree-s288.md](docs/unitree-s288.md)

```bash
python3 -m pip install -r tools/s288_pc/requirements.txt
PYTHONPATH=tools python3 -m s288_pc --help
PYTHONPATH=tools python3 -m unittest discover -s tools/s288_pc/tests -v
```

## Half-duplex bus buffering (S288)

Single-wire TTL half-duplex at 6 Mbps. Recommended level path (F405 or CH347 at 3.3 V ↔ servo SIGNAL):

- Buffer with **74LVC125** (`VCC = 3.3 V`, 5 V–tolerant inputs): one gate as open-drain TX (OE driven by UART TX, A tied to GND), another as RX clamp to 3.3 V.
- Bus pull-up: prefer **~1 kΩ to 5 V** when the SIGNAL line is 5 V logic; if bench measurement shows a true **3.3 V** bus, use a matching 3.3 V pull-up instead — do not assume without measuring.
- After each 20-byte TX, discard the TX echo, then read the 26-byte reply.

See [firmware/f405_gateway/README.md](firmware/f405_gateway/README.md) and [docs/unitree-s288-pc-tool.md](docs/unitree-s288-pc-tool.md) for wiring detail. **Not yet validated on every target board** — confirm levels and drive type before load motion.

## Quick start (ESP32-P4)

```bash
idf.py set-target esp32p4
idf.py menuconfig   # IMU / servo / optional F405 UART gateway
idf.py build flash monitor
```

Useful shell: `info` · `policy …` · `imu [fast]` · `servo …` · `servo f405` · `sound …` · `skill …` · `vision …` · `tof …` · `voice …`

Bake weights from host:

```bash
python3 tools/bake_policies.py --dir /path/to/onnx --out-dir .
idf.py build flash
sh host_test/run.sh   # includes f405_proto host tests
```

F405 host-only smoke (no ARM toolchain):

```bash
cd firmware/f405_gateway && make test
```

## Layout

```
components/duck_policy/     On-device INT8 inference
components/f405_gateway/    P4 UART client to STM32F405
components/imu/             ICM-42688 SPI (legacy / bring-up on P4)
components/servo_bus/       Feetech STS or Unitree S288 (legacy on P4)
components/sound/ vision/ tof/ voice/
firmware/f405_gateway/      STM32F405 gateway firmware skeleton
tools/s288_pc/              PC CH347 S288 debug CLI
main/main.cpp               50 Hz control loop
c5_wireless/                ESP32-C5 SDIO wireless
docs/                       Design notes (mostly Chinese)
```

Power-on: run `policy test` and confirm `servo off` on a stand before free standing.
