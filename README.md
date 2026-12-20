<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
A single-axis BLDC gripper controller on ESP32-S3: FOC firmware, a 3D digital-twin desktop app, and hardware design files.
</p>

<p align="center">
<b>English</b> | <a href="README.zh-CN.md">简体中文</a>
</p>

---

## Showcase

<p align="center">
<img src="images/easypicker-3d-structure.png" alt="EasyPicker 3D structure" width="720" />
</p>

<p align="center">
EasyPicker 3D structure: a single BLDC axis driving the rack-and-pinion two-jaw gripper.
</p>

<p align="center">
  <a href="images/showcase-device-gripper.jpg"><img src="images/showcase-device-gripper.jpg" width="42%" alt="EasyPicker v1.1 gripper assembly" /></a>
  &nbsp;
  <a href="images/showcase-device-prototype.jpg"><img src="images/showcase-device-prototype.jpg" width="42%" alt="EasyPicker v1.1 handheld prototype" /></a>
  <br />
  <a href="images/showcase-device-open.jpg"><img src="images/showcase-device-open.jpg" width="42%" alt="EasyPicker v1.1 mounted on an arm, gripper open" /></a>
  &nbsp;
  <a href="images/showcase-device-closed.jpg"><img src="images/showcase-device-closed.jpg" width="42%" alt="EasyPicker v1.1 mounted on an arm, gripper closed" /></a>
</p>

<p align="center">
  <sub>EasyPicker v1.1 hardware: gripper assembly, handheld prototype, and mounted on an arm with the gripper open and closed.</sub>
</p>

<p align="center">
  Demo videos: <a href="https://www.bilibili.com/video/BV1LLU5zuECw">【EasyPicker】给夹爪添加数字孪生</a> &emsp;|&emsp; <a href="https://www.bilibili.com/video/BV1R4C9ziEQw">【EasyPicker】给大家表演一手夹住AirPodsPro充电仓</a>
</p>

## Overview

EasyPicker drives a two-jaw gripper with a single 2808 BLDC motor and a rack-and-pinion
linkage. This repository contains the ESP32-S3 firmware (ESP-IDF 5.4.1 with
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)),
the EasyPicker Twin desktop app, and the hardware and mechanical design files.

- **FOC drive** — MP6540GU three-phase power stage with closed-loop current (iq/id), velocity
  and position control.
- **14-bit absolute angle** — MT6816 magnetic encoder over SPI, with parity checking.
- **Gripper control** — homing and travel calibration, open/close with force control, contact
  detection, holding and status telemetry.
- **Three control paths** — UART0 console, BLE (PIN-locked) and CAN (TWAI, 1 Mbit/s) share one
  command set.
- **On-board feedback** — 24-LED RGB ring, QMI8658 IMU, bus voltage and temperature monitoring.
- **Desktop companion** — EasyPicker Twin renders the gripper in 3D and provides live
  telemetry, curves, and session recording / replay.

## Repository layout

| Path | Contents |
| --- | --- |
| [`firmware/`](firmware/) | ESP-IDF 5.4.1 application for ESP32-S3 |
| [`desktop/`](desktop/) | EasyPicker Twin desktop app (Tauri 2, TypeScript, Three.js) |
| [`hardware/`](hardware/) | PCB projects, Gerbers and 3D views for the v1.1 driver board and RGB Ring |
| [`structure/`](structure/) | Complete assembly STEP model |
| [`docs/`](docs/) | Protocol references: serial commands, gripper protocol, CAN |
| [`scripts/`](scripts/) | Host-side capture, sweep and probing scripts |

## Hardware

| Signal | Pin | Note |
| --- | --- | --- |
| PWM A / B / C | IO17 / IO18 / IO21 | MP6540GU, MCPWM |
| nSLEEP / nFAULT | IO47 / IO48 | |
| Phase current A / B | IO1 / IO2 | ADC1, low-side shunt, 271.2 mV/A |
| Encoder CS / SCK / MISO / MOSI | IO38 / IO13 / IO12 / IO11 | MT6816, SPI2, mode 3 |
| CAN TX / RX | IO6 / IO7 | TWAI, 1 Mbit/s |
| RGB LED data | IO14 | 24-LED ring |
| IMU SDA / SCL | IO4 / IO5 | QMI8658 |
| Bus voltage / NTC | IO8 / IO10 | ADC |
| Node ID DIP switches | IO40 / IO41 / IO42 | node = DIP value + 1 |

2808 motor: 7 pole pairs, 24 V nominal supply (motion is enabled above 17 V), 1.0 A current limit.

## Getting started

### Firmware

Requirements: ESP-IDF 5.4.1 and an ESP32-S3 with 16 MB flash and 8 MB octal PSRAM (N16R8).

```sh
cd firmware
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p PORT flash          # ROM bootloader on the USB Serial/JTAG port
```

The console is on **UART0** (TX IO43 / RX IO44) at 115200 8N1, a separate port from the
flashing port. Type `h` for the tuning command list. `sdkconfig.defaults` sets 16 MB flash, octal PSRAM at 80 MHz and a
1 kHz FreeRTOS tick; after moving the project directory, run `idf.py fullclean` once.

First run over UART0:

```text
!CAL        # calibrate electrical zero and travel; keep the gripper clear
!START      # enable the driver
>50         # move to 50 % opening
#STATUS     # state, opening, force, current, temperature, fault
!STOP       # stop motion and disable the output stage
```

### Desktop app

EasyPicker Twin connects over BLE on Windows. Build requirements and usage are in
[`desktop/README.md`](desktop/README.md).

## Protocols and documentation

All interfaces share one command set (`!` control, `#` query / configuration, `>` motion) and
one serialized command queue. Protocol references are in Chinese under [`docs/`](docs/README.md).

| Interface | Transport | Reference |
| --- | --- | --- |
| Tuning console | UART0, single-letter commands | [`docs/serial-commands.md`](docs/serial-commands.md) |
| Gripper control | UART0 or BLE, `!` `#` `>` prefixes | [`docs/gripper-protocol.md`](docs/gripper-protocol.md) |
| Fieldbus | CAN (TWAI), 1 Mbit/s, 11-bit IDs | [`docs/can-protocol.md`](docs/can-protocol.md) |

BLE advertises as `EasyPicker-<3-byte MAC suffix>` and is locked by default; send
`!UNLOCK <pin>` with the 6-digit PIN printed in the UART0 boot log. UART0 is always unlocked.

## Firmware design

- **Tasks** — `foc` is pinned to core 1 at priority 20 and runs `motor.loopFOC()` then
  `motor.move(target)` on a 100 µs period; `uart` and `picker` run on core 0 for the tuning
  console and gripper protocol.
- **Timing** — the FOC loop is paced by `esp_timer` deadlines rather than `vTaskDelay`.
  `LowsideCurrentSense` blocks on the next MCPWM full event, which fixes the actual loop rate
  at about 4 kHz (encoder SPI 53 µs, low-side current sense ~105 µs, FOC math ~38 µs).
- **Torque control** — `foc_current` closes real iq/id current loops with the gains below.

| Loop | Gains |
| --- | --- |
| Current (iq / id) | P = 1.0, I = 50, LPF Tf = 1.5 ms |
| Velocity | P = 0.12, I = 1.0, LPF Tf = 4 ms |
| Position | P = 15, velocity limit 10 rad/s |

Gains were tuned on the bare motor shaft. After fitting the gripper linkage, re-check the
response with the `X` step recorder, since the linkage adds inertia and friction.

## Measured performance

With the gains above:

| Check | Result |
| --- | --- |
| Standstill position hold | 0.20 - 0.57° peak-to-peak, iq within ±40 mA |
| Velocity step, 1 rev/s | t90 12 - 13 ms, +71 - 75 % overshoot |
| Velocity 0.3 / 1.0 / 2.0 rev/s | ripple 5 / 4 / 3 %, no reversals or stalls |
| Position steps ±30°, +90°, +5° | error ≤ 0.14° |

## License

Licensed under the [Apache License 2.0](LICENSE).

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
