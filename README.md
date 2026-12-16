<p align="center">
<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=200&section=header&text=EasyPicker&fontSize=64&fontColor=FFFFFF&animation=fadeIn&desc=ESP-IDF%20%7C%20ESP32-S3&descAlignY=72&descSize=18" />
</p>

<h1 align="center">EasyPicker</h1>

<p align="center">
A single-axis BLDC picker controller on ESP32-S3: 14-bit magnetic encoder, integrated three-phase power stage, closed-loop current / velocity / position control.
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

## What this is

Firmware for a single BLDC axis on an ESP32-S3, built on ESP-IDF 5.4.1 with the official
[`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)
component. The only hand-written driver is the encoder.

- **FOC drive** on an MP6540GU three-phase power stage, with real iq/id current control
- **14-bit absolute angle** from an MT6816 over SPI, with parity checking
- **Three cascaded loops**: current, velocity, position
- **On-target diagnostics** over one serial port: live gains and currents, step response,
  jitter, per-stage timing, an on-chip trace

## Hardware

| Signal | Pin | Note |
| --- | --- | --- |
| PWMA / B / C | IO17 / 18 / 21 | MP6540GU, MCPWM |
| nSLEEP / nFAULT | IO47 / IO48 | |
| Phase current A / B | IO1 / IO2 | ADC1, low-side shunt, 271.2 mV/A |
| Encoder CS / SCK / MISO / MOSI | IO38 / 13 / 12 / 11 | MT6816, SPI2, mode 3 |

7 pole pairs, 12 V supply, 3 V voltage limit, 0.8 A current limit.

## Build

```sh
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p COMx flash          # ROM loader answers on USB Serial/JTAG
```

Console is on **UART0** at 115200, a different port from the flashing one. Type `h` over
serial for the command list.

`sdkconfig.defaults` sets the target, 16 MB flash, octal PSRAM at 80 MHz and a 1 kHz FreeRTOS
tick — the component needs that tick rate or the motor misbehaves. `build/` holds absolute
paths, so after moving the directory run `idf.py fullclean` once.

## How it runs

Two pinned tasks. **`foc`** on core 1 at priority 20 runs `motor.loopFOC()` then
`motor.move(target)` on a 100 µs period, paced by an `esp_timer` deadline rather than
`vTaskDelay` so the period does not round up to tick boundaries; it never blocks, which is why
`CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n`. **`console`** on core 0 parses one-letter
commands off UART0.

Torque control is `foc_current`: the component's `LowsideCurrentSense` runs a real iq/id loop.
It samples by waiting on the next MCPWM full event — the one instant all three low-side FETs are
guaranteed on — and that wait is what sets the loop period.

| Loop | Values |
| --- | --- |
| Current (iq/id) | P = 1.0, I = 50, LPF Tf = 1.5 ms |
| Velocity | P = 0.12, I = 1.0, LPF Tf = 4 ms |
| Position | P = 15, velocity limit 10 rad/s |

These current values were re-tuned on the 24 V branch with the bare motor shaft (no gripper
linkage fitted yet) using the `X` step recorder: 10 deg step, 0.4 A cap, 10 rad/s limit gives
t50 50-65 ms, t90 120-250 ms, 2-7 % overshoot. Re-check and retune with `X` after assembling
the gripper, since the linkage adds inertia and friction.

The current gains are worth a note: the library's own bandwidth formula
(`P = L·2π·BW`, `I = R·2π·BW`) is unstable on this motor even at 20 Hz, because the sampling
delay eats the phase margin. Measured parameters are R = 5.563 Ω, L = 1.598 mH, and a stability
grid found 2.0 / 100 as the usable fast point. Going to 0.2 / 20 gives a quieter hold (0.04°)
but a 32 ms torque rise instead of 14 ms.

## Measured

The loop rate is set by the current-sense wait, not by the 100 µs task period:

| Stage | Cost |
| --- | --- |
| Encoder SPI (2 frames at 16 MHz) | 53 µs |
| Low-side current sense | ~105 µs |
| Remaining FOC math | ~38 µs |

That lands at **~4 kHz**. With the shipped gains:

| Check | Result |
| --- | --- |
| Standstill, position hold | 0.20-0.57° peak-to-peak, iq within ±40 mA |
| Velocity step 1 rev/s | t90 12-13 ms, +71-75 % overshoot |
| Velocity 0.3 / 1.0 / 2.0 rev/s | ripple 5 / 4 / 3 %, no reversals, no stalls |
| Position steps ±30°, +90°, +5° | error ≤ 0.14° |

## Limits

- **The carrier is 20 kHz and `driver.pwm_frequency` is ignored.** The component derives
  `period_ticks` from the compile-time macro `_PWM_FREQUENCY`, so assigning the member does
  nothing. Raising it needs a component patch, and it trades against the low-side window: at
  duty 0.6 a 20 kHz carrier leaves only ~20 µs for a two-channel conversion.
- **4 kHz is 1/5 of the carrier, not a coincidence.** The loop blocks on a carrier event every
  iteration, so its period quantises to whole carrier periods.
- **The ~105 µs low-side cost is half wait, half conversion.** The wait can never exceed one
  carrier period (50 µs), so the two `adc_oneshot` reads take the rest at ~24 µs per channel.

Two sampling alternatives were built and rejected, both on side branches with the reasoning in
their commits: an ISR-timed sampler (5.2 µs per read) and a DMA `adc_continuous` sampler
(4.2 µs, which even lifted the loop to 10 kHz). Neither produced currents trustworthy enough to
close the loop. Continuous mode has no PWM trigger, so samples are not guaranteed to land in the
low-side window, and phase A/B are 12 µs apart. The blocking wait buys correctness, not just
latency.

## Protocol

The protocol references live in [`docs/`](docs/README.md) (Chinese):

| Layer | Interface | Document |
| --- | --- | --- |
| Motor tuning | UART0, single-letter commands | [`docs/serial-commands.md`](docs/serial-commands.md) |
| Gripper control | UART0, `!` `#` `>` prefixes | [`docs/gripper-protocol.md`](docs/gripper-protocol.md) |
| Fieldbus | CAN (TWAI), 1 Mbit/s | [`docs/can-protocol.md`](docs/can-protocol.md) |

The tuning console and the gripper layer share **UART0** at 115200 8N1. A line whose first byte is
`!`, `#` or `>` goes to the gripper; every other line is parsed as a single-letter tuning command
(`h` prints the short list). The two are not arbitrated — whichever arrives is executed.

## Notes worth knowing

- **MT6816 needs CS setup/hold time.** Without it the first bit after CS is sampled too early,
  the angle MSB reads back as zero, and the angle appears to jump 180° while `initFOC()` fails
  with `zero_elec = -12345`. `cs_ena_pretrans = 8`, `cs_ena_posttrans = 4`.
- **SPI byte order.** The IDF driver sends `tx_buffer` byte by byte, so a `uint16_t` command
  word would go out little-endian first. Frames are built as explicit `uint8_t[2]` arrays.
- **Do not suspend the FOC task mid-cycle.** Suspending it while a polling SPI transaction is in
  flight leaves the driver stuck and every later read fails. Use the pause flag the loop checks.
- **nSLEEP reads back 0 when the pin is output-only.** `GPIO_MODE_OUTPUT` leaves the input path
  disabled, so `gpio_get_level()` always returns 0. Reconfigure as `GPIO_MODE_INPUT_OUTPUT`.
- **The FOC loop overwrites open-loop tests.** `motor.move()` runs every 100 µs, so a voltage
  written from the console is replaced immediately. Open-loop probes pause the loop first.
- **The rack mechanism does not self-lock.** With the driver unpowered the rack slides under its
  own weight — one power cycle cost about 8% of travel (~17°). The position at power-up is not
  trustworthy; run `#HOME` to rebuild the reference, or accept the error.
- **The position loop has dead-point error.** Near the mechanical end, error reaches several
  degrees over 210.7° of travel, so an angle threshold alone misfires; a motionless window
  (displacement ≤ 0.2° across `kStallWindows` samples) is required on top.
- **Slow stick-slip fakes "motionless".** At 0.05 A the rack moves in jerks and can satisfy the
  motionless window, reporting arrival early. For low-force commands read the residual angle
  instead of trusting `ok pos`.

## License

Licensed under the [Apache License 2.0](LICENSE).

<img src="https://capsule-render.vercel.app/api?type=waving&color=0:00C6FF,100:0072FF&height=90&section=footer" alt="EasyPicker 页脚" width="100%" />
