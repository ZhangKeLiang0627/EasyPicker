<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn&desc=PlatformIO%20%7C%20Arduino%20%7C%20ESP32-S3&descAlignY=72&descSize=18" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
A single-axis BLDC picker controller on ESP32-S3: 14-bit magnetic encoder, integrated 3-phase power stage, 6-axis IMU and CAN.
</p>

---

## Features

- **FOC-ready drive** via [SimpleFOC](https://github.com/simplefoc/Arduino-FOC) on an MP6540 three-phase power stage
- **14-bit absolute angle** from an MT6816 magnetic encoder over SPI
- **6-axis motion sensing** through a QMI8658A over I2C
- **CAN bus** on the ESP32-S3 native TWAI controller at 1 Mbps
- **Board-level ADC calibration** with multi-point piecewise-linear correction on top of the eFuse two-point data
- **Rachel-style HAL**: single-instance HAL with static forwarding, one component per peripheral

## Peripherals

| Chip | Function | Interface | Pins |
| --- | --- | --- | --- |
| MP6540GU | 3-phase BLDC power stage | 3× PWM | PWMA/B/C = IO17/18/21, nSLEEP = IO47, nFAULT = IO48 |
| MT6816 | 14-bit magnetic encoder | SPI mode 3 | CS = IO38, SCK = IO13, MISO = IO12, MOSI = IO11 |
| QMI8658A | 6-axis IMU | I2C 0x6B | SDA = IO5, SCL = IO4, INT1 = IO39 |
| SIT3051 | CAN transceiver | TWAI | TX = IO6, RX = IO7 |
| — | Input voltage | ADC1 | IO8 (10k/1k divider, ×11) |
| — | NTC temperature | ADC1 | IO10 |
| WS2812 | RGB strip | RMT | IO14 |
| — | Board ID | GPIO | ID0/1/2 = IO42/41/40 |

## Current sensing

The MP6540 mirrors phase current on SO only while its low-side MOSFET conducts, so
sampling must land inside that window. The MCPWM timers run centre-aligned, which puts
the low-side window symmetrically around the carrier peak and makes it `(1 - D) * T` wide.
The sampler syncs on the carrier valley and starts at `Dmax * T/2 + blanking`, i.e. at the
window edge, so the two sequential 12-bit conversions stay inside the window as duty rises.

A conversion that would run past the window is **discarded and the previous sample is
held**, never fed to the current PI. Without that, roughly 23 % of cycles at elevated duty
delivered high-side garbage, which drove the current loop into a limit cycle (iq swinging
-0.9..+1.2 A, uq railing) and made the rotor jerk. Per-cycle duty is read back from the
driver, and every cycle reports whether the conversions fit (`ovr` / `drop` in `m`).

Carrier is 10 kHz, and **this bounds the usable phase voltage**:

```
low-side window = (0.5 - |U| / Vbus) * T   must exceed the two-phase conversion time
```

With an 18 µs conversion at Vbus 12 V that caps |U| at about 3.8 V. The shipped limit is
3.0 V. Raising it needs a faster SAR conversion, not a bigger constant.

## Control structure

Three loops, explicitly separated in time:

| Loop | Rate | Notes |
| --- | --- | --- |
| Current (iq/id) | 10 kHz | one iteration per carrier, inside `loopFOC()` |
| Velocity | 1 kHz | own PI, output is an iq command, `HAL_FOC_OUTER_DIVIDER` |
| Position | 1 kHz | sqrt velocity profile feeding the velocity loop |

The velocity loop runs on its own estimator rather than `shaft_velocity`: the encoder's
internal PLL has no bound on its integral state and diverges under load reversal, whereas
an 8 ms window on absolute angle stays stable. Its integral is clamped to a small budget
(`HAL_MOTOR_VEL_INTEGRAL_LIMIT`) instead of the full current limit — clamping to 1 A let
the integrator wind up while the rotor was stuck and then slam it free.

## Build notes

Two dependency constraints worth knowing before touching versions:
- **SimpleFOC is pinned to 2.3.3.** From 2.3.4 the ESP32 driver moved from LEDC to MCPWM and requires ESP-IDF 5.x, which this platform does not provide.

- **`Arduino-FOC-drivers` v1.0.9 ships one module that does not compile.** Its `motors/HybridStepperMotorOld` still overrides `int init()`, but SimpleFOC 2.3.3 declares `void init()`. That single directory is excluded from the build by `scripts/prune_focdrivers.py`, wired in through `extra_scripts`, so it runs automatically — **no manual step, a plain `pio run` on a fresh clone works**. Note this is the *stepper* driver; this project drives a BLDC motor and never references it, so nothing used is removed. SimpleFOC itself is unmodified. Remove the hook once upstream corrects the signature (still present on `master`).

## Getting started

```sh
pio run                                  # build
pio run -t upload --upload-port COMx     # flash
pio device monitor --baud 115200         # serial report
```

Serial output reports IMU, encoder, power, CAN and motor state on independent schedules.

## Status

| Subsystem | State |
| --- | --- |
| Project skeleton / HAL | done |
| IMU QMI8658A | done |
| CAN TWAI 1 Mbps | done |
| Peripherals (ADC / NTC / RGB / board ID) | done |
| Encoder MT6816 | done |
| Motor MP6540 open loop | done |
| Current loop | done, tracks iq to within 1 mA |
| Velocity loop | usable from 0.5 rev/s up, ±5 % |
| Position loop | holds within 2°, residual sway <4° |

Known limits, measured rather than assumed:

- **Below ~1 rev/s** the speed swings on a ~15 Hz cycle that does not scale with speed, so it
  is control-loop self-excitation rather than cogging. At 1 rev/s the measured speed runs
  between 300 and 1400 deg/s.
- **The FOC task only reaches ~5.4 kHz** although the carrier is 10 kHz: one iteration costs
  about 110 µs, so roughly every second valley is skipped. This halves every loop bandwidth
  and is the leading suspect for the low-speed sway above. `m` reports the measured rate.
- **Above 3.8 V** phase voltage the low-side window can no longer hold both conversions.
- Small position steps (<15°) overshoot because breaking stiction needs a torque that a
  closed loop cannot apply gradually.

## License

Licensed under the [Apache License 2.0](LICENSE).

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
