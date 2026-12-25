<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
A single-axis BLDC picker built on ESP32-S3: MCU firmware, a 3D digital-twin desktop app, power board design, and 3D structure files.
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
  <sub>EasyPicker 3D structure: a single BLDC axis driving a two-jaw picker through a rack-and-pinion and a miniature linear guide.</sub>
</p>

<p align="center">
  <a href="images/showcase-device-gripper.jpg"><img src="images/showcase-device-gripper.jpg" width="42%" alt="EasyPicker picker assembly" /></a>
  &nbsp;
  <a href="images/showcase-device-prototype.jpg"><img src="images/showcase-device-prototype.jpg" width="42%" alt="EasyPicker handheld prototype" /></a>
  <br />
  <a href="images/showcase-device-open.jpg"><img src="images/showcase-device-open.jpg" width="42%" alt="EasyPicker mounted on an arm, picker open" /></a>
  &nbsp;
  <a href="images/showcase-device-closed.jpg"><img src="images/showcase-device-closed.jpg" width="42%" alt="EasyPicker mounted on an arm, picker closed" /></a>
</p>

<p align="center">
  <sub>EasyPicker hardware: picker assembly, handheld prototype, and mounted on an arm with the picker open and closed.</sub>
</p>

<p align="center">
  Demo videos: <a href="https://www.bilibili.com/video/BV1LLU5zuECw">【EasyPicker】给夹爪添加数字孪生</a> &emsp;|&emsp; <a href="https://www.bilibili.com/video/BV1R4C9ziEQw">【EasyPicker】给大家表演一手夹住AirPodsPro充电仓</a>
</p>

## Overview

EasyPicker is a two-jaw picker driven by a single 2808 BLDC motor through a rack-and-pinion
and a miniature linear guide. This repository contains the ESP32-S3 firmware (ESP-IDF 5.4.1 with
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)),
the EasyPicker Twin desktop app, and the hardware and mechanical design files.

- **FOC drive** — MP6540GU three-phase power stage (30 V / 3 A max) with closed-loop current
  (iq/id), velocity and position control.
- **14-bit absolute angle** — MT6816 magnetic encoder over SPI, with parity checking.
- **Picker control** — homing and travel calibration, open/close with force control, contact
  detection, holding and status telemetry.
- **Control interfaces** — UART0 and BLE (PIN-locked) share one text command set,
  [**Gripper Command**](docs/gripper-protocol.md) (`!` `#` `>`);
  CAN (TWAI, 1 Mbit/s) uses its own frame protocol, the same CAN bus protocol as the
  [Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) arm.
- **On-board feedback** — 24-LED RGB ring, QMI8658 IMU, bus voltage and temperature monitoring.
- **Desktop companion** — EasyPicker Twin renders the picker in 3D and provides live telemetry,
  curves, and session recording / replay.

## Repository layout

| Path | Contents |
| --- | --- |
| [`firmware/`](firmware/) | ESP-IDF 5.4.1 application for ESP32-S3 |
| [`desktop/`](desktop/) | EasyPicker Twin desktop app (Tauri 2, TypeScript, Three.js) |
| [`hardware/`](hardware/) | PCB projects, Gerbers and 3D views for the core driver board and RGB Ring |
| [`structure/`](structure/) | Complete assembly STEP model |
| [`docs/`](docs/) | Protocol references: serial commands, picker protocol, CAN |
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

**Motor:** currently the 2808, 7 pole pairs, 24 V nominal supply, 1.0 A current limit.

## Getting started

### Firmware

Requirements: ESP-IDF 5.4.1 and an ESP32-S3 with 16 MB flash and 8 MB octal PSRAM (N16R8).

```sh
cd firmware
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p PORT flash          # flash over the USB port (USB Serial/JTAG)
```

Firmware is flashed over the USB port. The console is on **UART0** (TX IO43 / RX IO44) at
115200 8N1; type `h` for the tuning command list. `sdkconfig.defaults` sets 16 MB flash,
octal PSRAM at 80 MHz and a 1 kHz FreeRTOS tick; after moving the project directory, run
`idf.py fullclean` once.

First run over UART0:

```text
!CAL        # calibrate electrical zero and travel; keep the picker clear
!START      # enable the driver
>50         # move to 50 % opening
#STATUS     # state, opening, force, current, temperature, fault
!STOP       # stop motion and disable the output stage
```

### Desktop app

EasyPicker Twin connects over BLE on Windows and macOS. Build requirements and usage are in
[`desktop/README.md`](desktop/README.md).

## Protocols and documentation

UART0 and BLE share one text command set, the **Gripper Command** (`!` control, `#` query / configuration, `>` motion), serialized through one command queue of 16 slots; UART0 also carries single-letter tuning commands.
CAN is a binary frame protocol separate from the text set. Protocol references are in Chinese
under [`docs/`](docs/README.md).

| Interface | Transport | Reference |
| --- | --- | --- |
| Tuning console | UART0, single-letter commands | [`docs/serial-commands.md`](docs/serial-commands.md) |
| Picker control | UART0 or BLE, `!` `#` `>` prefixes | [`docs/gripper-protocol.md`](docs/gripper-protocol.md) |
| Fieldbus | CAN (TWAI), 1 Mbit/s, 11-bit IDs | [`docs/can-protocol.md`](docs/can-protocol.md) |

The CAN frame protocol follows the CAN bus protocol of the
[Dummy-Robot](https://github.com/peng-zhihui/Dummy-Robot) arm.

BLE advertises as `EasyPicker-<3-byte MAC suffix>` and is locked by default; send
`!UNLOCK <pin>` with the 6-digit PIN printed in the UART0/USB boot log.

## Firmware design

The firmware runs on the ESP32-S3 with ESP-IDF and FreeRTOS in seven tasks: `foc` owns core 1 and runs the three loops at 4 kHz, while core 0 hosts `uart`, `nimble_host`, `command`, `picker`, `led` and `bletx`. UART0 and BLE use the Gripper Command through one command queue of 16 slots; CAN uses its own TWAI frame protocol (Dummy-Robot) and is polled by the `picker` task every 10 ms and passed straight to the same `picker_gripper` state machine, bypassing the command queue.

In both diagrams, light-blue boxes are FreeRTOS tasks, grey cylinders are queues, the green box is the shared picker state machine, white boxes are processing stages or interfaces, and dashed arrows are replies or status feedback.

### Command path

```mermaid
flowchart TB
    subgraph PCS["Input · Gripper Command"]
        UART["UART0 serial<br/>115200 8N1"]
        BLE["BLE radio<br/>GATT write"]
    end

    subgraph CANIN["Input · CAN frame protocol"]
        CAN["CAN bus<br/>1 Mbit/s · 11-bit standard frames"]
    end

    subgraph ACCESS["Access layer"]
        UARTRX["UART RX task · uart<br/>byte-by-byte read, 2 ms timeout<br/>line assembly"]
        NIMBLE["BLE host task · nimble_host<br/>event-driven · write callback<br/>submits lines"]
        PARSE["Command parser<br/>control / query / motion / tuning"]
        QUEUE[("Command queue<br/>16 slots")]
        CMD["Command task · command<br/>dequeues one at a time"]
        EXEC["Command dispatch<br/>auth check → control / query / motion"]
        TUNING["Low-level tuning<br/>UART0 only"]
        CANRX["CAN frame handling<br/>polled by picker task every 10 ms<br/>node ID / broadcast filter"]
    end

    subgraph APP["Application layer"]
        GRIPPER["Picker state machine<br/>self-test · calibration · open/close<br/>hold · fault"]
    end

    subgraph OUT["Reply path"]
        RESP["Reply routing<br/>back to the source channel"]
        UARTOUT["UART0 output"]
        REPLYQ[("BLE reply queue<br/>8 slots")]
        BLETX["BLE TX task · bletx<br/>chunked to MTU"]
        CANOUT["CAN replies / status events<br/>sent directly from picker task"]
    end

    UART --> UARTRX --> PARSE
    BLE --> NIMBLE --> PARSE
    PARSE --> QUEUE --> CMD
    CMD -->|tuning line| TUNING
    CMD -->|control / query / motion| EXEC --> GRIPPER
    EXEC -.->|reply| RESP
    RESP --> UARTOUT
    RESP --> REPLYQ --> BLETX
    CAN --> CANRX -->|own frame protocol · skips the queue| GRIPPER
    GRIPPER -.->|"query reply / status event"| CANOUT

    classDef task fill:#e9f1fb,stroke:#4a6fa5,stroke-width:1.5px,color:#16233a
    classDef queue fill:#eef2f7,stroke:#7f90a6,stroke-width:1.2px,color:#16233a
    classDef stage fill:#ffffff,stroke:#b9c7d8,stroke-width:1.2px,color:#1f2d3d
    classDef state fill:#e8f5ef,stroke:#3f8f7a,stroke-width:1.5px,color:#14352c
    class UARTRX,NIMBLE,CMD,BLETX task
    class QUEUE,REPLYQ queue
    class GRIPPER state
    class UART,BLE,CAN,PARSE,EXEC,TUNING,CANRX,RESP,UARTOUT,CANOUT stage
    style PCS fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style CANIN fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style ACCESS fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    style APP fill:#eff8f4,stroke:#c9e3d9,stroke-width:1px,color:#2f6b5c
    style OUT fill:#f4f7fb,stroke:#d3dfec,stroke-width:1px,color:#33506f
    linkStyle default stroke:#8494a8,stroke-width:1.1px
```

The CAN bus uses its own Dummy-Robot frame protocol: frames are polled by the `picker` task
every 10 ms and handed straight to the same picker state machine, bypassing the command queue;
replies and status events go back out on CAN from that same task.

### Tasks and data flow

Seven tasks run in total: `uart`, `nimble_host`, `command`, `picker`, `led` and `bletx` on core 0, plus `foc` on core 1 (light-blue boxes below). `nimble_host` is created by the NimBLE port and the other six by firmware code. Queues, the state machine and the sampling stages are not tasks; IMU, bus voltage, NTC and CAN are all polled inside the `picker` task. ESP-IDF system tasks (IDLE0, IDLE1, Tmr Svc, etc.) are omitted.

```mermaid
flowchart TB
    IMU["IMU attitude sampling"]
    VBUS["Bus voltage sampling"]
    NTC["NTC temperature sampling"]
    CANRX["CAN bus receive"]

    UART["UART RX task · uart<br/>byte-by-byte read, 2 ms timeout<br/>submits lines"]
    NIMBLE["BLE host task · nimble_host<br/>event-driven · write callback<br/>submits lines"]
    QCMD[("Command queue<br/>16 slots")]
    CMD["Command task · command<br/>blocks on queue · one at a time<br/>includes UART0 tuning"]

    PICKER["picker task<br/>10 ms period (100 Hz)<br/>sampling · state machine · CAN · framing"]
    GRIPPER["Picker state machine<br/>self-test · calibration · open/close<br/>hold · fault"]
    FOC["foc task<br/>4 kHz<br/>current · velocity · position loops"]
    MOTOR["Motor · encoder · phase current sensing"]

    CANOUT["CAN replies / status events (0x33)"]
    LED["LED task · led<br/>20 ms period (50 Hz)<br/>drives 24 ring LEDs"]
    RING["24-LED ring"]
    TQ[("BLE telemetry queue<br/>8 slots")]
    RQ[("BLE reply queue<br/>8 slots")]
    BLETX["BLE TX task · bletx<br/>event-driven (task notify)<br/>chunks to MTU"]
    HOST["Desktop app"]

    UART -->|text lines| QCMD
    NIMBLE -->|text lines| QCMD
    QCMD -->|one at a time| CMD
    CMD -->|request| GRIPPER
    CMD -.->|reply| RQ --> BLETX
    PICKER -->|10 ms step| GRIPPER
    GRIPPER -->|target / limits| FOC
    FOC -->|PWM drive| MOTOR
    MOTOR -.->|encoder / phase current feedback| FOC
    MOTOR -.->|encoder angle| PICKER
    IMU --> PICKER
    VBUS --> PICKER
    NTC --> PICKER
    CANRX --> PICKER
    PICKER -->|state change / query reply| CANOUT
    PICKER -->|mode & progress| LED
    LED -->|RMT pixel stream| RING
    PICKER -->|"status / attitude / sync / LED frame"| TQ --> BLETX
    BLETX -->|BLE notify| HOST

    classDef task fill:#e9f1fb,stroke:#4a6fa5,stroke-width:1.5px,color:#16233a
    classDef queue fill:#eef2f7,stroke:#7f90a6,stroke-width:1.2px,color:#16233a
    classDef stage fill:#ffffff,stroke:#b9c7d8,stroke-width:1.2px,color:#1f2d3d
    classDef state fill:#e8f5ef,stroke:#3f8f7a,stroke-width:1.5px,color:#14352c
    class UART,NIMBLE,CMD,PICKER,LED,BLETX,FOC task
    class QCMD,TQ,RQ queue
    class GRIPPER state
    class IMU,VBUS,NTC,CANRX,MOTOR,CANOUT,RING,HOST stage
    linkStyle default stroke:#8494a8,stroke-width:1.1px
```

The light language follows the picker state: warm-white boot sweep, three-stage green self-check,
green idle breath, blue arc whose length is the opening, orange hold pulses, red fault square wave
or blink codes for blocked reasons, dim white standby, and a magenta heartbeat when uncalibrated.
`#LED r g b` overrides with a manual colour; `#LED 0` returns to auto.

The `foc` task is paced by `esp_timer` deadlines rather than `vTaskDelay`. Actual loop rate
follows `LowsideCurrentSense`, which blocks on the next MCPWM full event: 4 kHz (encoder SPI
53 µs, low-side current sense ~105 µs, FOC math ~38 µs).

## Measured performance

Loop gains (tuned on the bare motor shaft; after fitting the picker linkage, re-check the
response with the `X` step recorder, since the linkage adds inertia and friction):

| Loop | Gains |
| --- | --- |
| Current (iq / id) | P = 1.0, I = 50, LPF Tf = 1.5 ms |
| Velocity | P = 0.12, I = 1.0, LPF Tf = 4 ms |
| Position | P = 15, velocity limit 10 rad/s |

Measured with these gains:

| Check | Result |
| --- | --- |
| Standstill position hold | 0.20 - 0.57° peak-to-peak, iq within ±40 mA |
| Velocity step, 1 rev/s | t90 12 - 13 ms, +71 - 75 % overshoot |
| Velocity 0.3 / 1.0 / 2.0 rev/s | ripple 5 / 4 / 3 %, no reversals or stalls |
| Position steps ±30°, +90°, +5° | error ≤ 0.14° |

## License

Licensed under the [Apache License 2.0](LICENSE).

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
