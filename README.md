<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn&desc=ESP-IDF%20%7C%20ESP32-S3&descAlignY=72&descSize=18" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
A single-axis BLDC picker controller on ESP32-S3: 14-bit magnetic encoder, integrated 3-phase power stage, 6-axis IMU and CAN.
</p>

<p align="center">
<b>English</b> | <a href="README.zh-CN.md">简体中文</a>
</p>

---

## Repository layout

- `firmware/` — the ESP-IDF implementation. This is what the default branch builds.
  See [`firmware/README.md`](firmware/README.md) for its internals, tuning and measurements.
- The Arduino/PlatformIO implementation lives on the `main` branch (`src/` plus
  `platformio.ini`). The remainder of this document — features, current-sensing notes,
  build notes and status — describes that port, and its measurements and quirks do not
  carry over to `firmware/`. The pin tables apply to both.

### Firmware quick start

```sh
cd firmware
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p COMx flash
```

Console is on UART0 at 115200. Type `h` over serial for the command list.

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

**This bounds the usable phase voltage and the carrier at the same time:**

```
low-side window = (1 - D) * T        must exceed the two-phase conversion (18 µs)
```

| Carrier | Period | Window at D=0.5 | Max duty for 18 µs | Max \|U\| at 12 V |
| --- | --- | --- | --- | --- |
| 10 kHz | 100 µs | 50 µs | 0.82 | 3.8 V |
| 15 kHz | 66.7 µs | 33 µs | 0.73 | **2.8 V** |
| 20 kHz | 50 µs | 25 µs | 0.64 | 1.7 V |

So a higher carrier buys a faster loop but costs voltage headroom, and both are capped by
the same slow converter. Measured at the shipped 3.0 V limit and light load, duty stays near
0.52, so 15 kHz still leaves a 33 µs window — that is the chosen operating point.

### ADC throughput, measured

The sampler drives the RTC controller directly. Measured cost per 12-bit conversion:

| SAR clock divider | per conversion | busy-wait polls |
| --- | --- | --- |
| 1 | 7.0 µs | 11 |
| 2 | 8.2 µs | 14 |
| 4 | 10.5 µs | 20 |
| 8 | 15.2 µs | 32 |

Extrapolating to divider 0 leaves a ~5.9 µs floor, so the cost is dominated by the RTC
domain round trip rather than the SAR itself. Divider 1 is the shipped setting: it is both
faster and, contrary to an earlier assumption, no noisier (idle offset repeats to 1 LSB).

The IDF-facing APIs are far worse, which rules them out for this use:

| Path | per conversion |
| --- | --- |
| RTC controller, driven directly | 7.0 µs |
| `adc1_get_raw`, RTC mode | 25.6 µs |
| `adc1_get_raw`, digital-controller mode | 25.5 µs |

Both `adc1_get_raw` paths cost the same 25.5 µs, so the overhead is in the driver (arbiter
locking, calibration), not in either controller. Exploiting the faster APB digital
controller therefore needs `adc_continuous` with DMA, which is an ESP-IDF 5.x API —
Arduino-ESP32 3.0.x wraps IDF 4.4 and does not ship `esp_adc`. Switching to IDF 4.4 would
change nothing; reaching ~2 µs conversions needs IDF 5.x.

### Why not skip the window sync

A common shortcut is to call `adc1_get_raw()` anywhere in the loop and average many reads.
That works only if the current loop is not closed: outside the low-side window the shunt
amplifier output does not represent phase current, so such a reading is fine for a display
and useless for a controller. This design needs torque accuracy and overcurrent protection,
so the window sync stays.

### MCPWM duty writes

`mcpwm_set_duty()` costs 7.5 µs per call, 22 µs per cycle for three phases. Writing the
compare register directly takes 1.5 µs. **The trap:** `TSTMP_A` only holds the compare
value; the shadow-transfer flag `A_SHDW_FULL` lives in a different register (`STMP_CFG`,
bit 8). Writing the compare without setting that flag leaves the new duty in the shadow and
the PWM keeps emitting the old one, which silently corrupts commutation. Both writes are
required. Measured effect at 15 kHz: `setPwm` 7.54 -> 1.46 µs, `loopFOC` 25.7 -> 6.8 µs.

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

## Build notes (Arduino implementation, branch `main`)

Two dependency constraints worth knowing before touching versions:
- **SimpleFOC is pinned to 2.3.3.** From 2.3.4 the ESP32 driver moved from LEDC to MCPWM and requires ESP-IDF 5.x, which this platform does not provide.

- **`Arduino-FOC-drivers` v1.0.9 ships one module that does not compile.** Its `motors/HybridStepperMotorOld` still overrides `int init()`, but SimpleFOC 2.3.3 declares `void init()`. That single directory is excluded from the build by `scripts/prune_focdrivers.py`, wired in through `extra_scripts`, so it runs automatically — **no manual step, a plain `pio run` on a fresh clone works**. Note this is the *stepper* driver; this project drives a BLDC motor and never references it, so nothing used is removed. SimpleFOC itself is unmodified. Remove the hook once upstream corrects the signature (still present on `master`).

### Getting started (Arduino implementation, branch `main`)

```sh
pio run                                  # build
pio run -t upload --upload-port COMx     # flash
pio device monitor --baud 115200         # serial report
```

Serial output reports IMU, encoder, power, CAN and motor state on independent schedules.

## Status (Arduino implementation, branch `main`)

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

- **Below ~1 rev/s** the speed swings on a ~15 Hz cycle and occasionally reverses. At
  0.5 rev/s the speed deviation is 80-130 deg/s against a 180 deg/s target, with 0-3 % of
  samples moving backwards. Tuning the velocity window between 3.8 and 30 ms does not
  remove it, and neither does gain shaping, so the remaining suspects are cogging plus
  stiction feeding the loop — a cogging feedforward or an observer-based velocity estimate
  is the next thing to try, not more PID work.
- **The FOC task reaches ~7.6 kHz on a 15 kHz carrier**, not the full rate: remaining cost is
  the 18 µs ADC conversion plus task jitter (`cycle` peaks at 548 µs when the Arduino loop
  task on core 1 gets scheduled). A 20 kHz carrier pushes the update rate to 9.9 kHz but
  discards 11-21 % of samples, so 15 kHz is the balance point. `m` reports the measured rate.
- **Above 3.8 V** phase voltage the low-side window can no longer hold both conversions.
- Small position steps (<15°) overshoot because breaking stiction needs a torque that a
  closed loop cannot apply gradually.

## License

Licensed under the [Apache License 2.0](LICENSE).

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
