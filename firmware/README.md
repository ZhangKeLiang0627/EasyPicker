# EasyPicker firmware (ESP-IDF)

Single-axis BLDC controller: 14-bit magnetic encoder, integrated three-phase power stage,
closed-loop current / velocity / position control. This directory is what the default branch
builds. The Arduino/PlatformIO implementation lives on the `main` branch.

## Libraries

The only dependency is the official SimpleFOC port from the ESP-IDF component registry,
pinned in `main/idf_component.yml`:

| Component | Version | Provides |
| --- | --- | --- |
| `espressif/esp_simplefoc` | 1.4.2 | `BLDCMotor`, `BLDCDriver3PWM`, `LowsideCurrentSense`, MCPWM port |
| ESP-IDF | 5.4.1 | SDK (the component declares `idf >= 5.0`) |

Motor and encoder glue is local: `main/mt6816_sensor.*` is the only custom driver.

## Hardware

| Signal | Pin | Note |
| --- | --- | --- |
| PWMA / B / C | IO17 / 18 / 21 | MP6540GU, MCPWM |
| nSLEEP / nFAULT | IO47 / IO48 | |
| Phase current A / B | IO1 / IO2 | ADC1, 271.2 mV/A |
| Encoder CS / SCK / MISO / MOSI | IO38 / 13 / 12 / 11 | MT6816, SPI2, mode 3 |

7 pole pairs, 12 V supply, 3 V voltage limit, 0.8 A current limit.

## Build

```sh
cd firmware
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p COMx flash          # ROM loader answers on USB Serial/JTAG
```

Console is on **UART0** at 115200, a different port from the flashing one. On this machine
the environment needs three variables before `idf.py` works, because `export.ps1` derives the
shell name from the parent process and gets `powershell.EXE`, which it rejects:

```powershell
$env:IDF_TOOLS_PATH      = "D:\Programs\Espressif\v5.4.1"
$env:IDF_PYTHON_ENV_PATH = "D:\Programs\Espressif\v5.4.1\python_env\idf5.4_py3.11_env"
$env:ESP_IDF_SHELL       = "powershell.exe"
. D:\Programs\Espressif\v5.4.1\frameworks\esp-idf-v5.4.1\export.ps1
```

`sdkconfig.defaults` sets the target, 16 MB flash, octal PSRAM at 80 MHz, and a 1 kHz FreeRTOS
tick — the component requires that tick rate or the motor misbehaves. If the directory is moved
or renamed, `build/` holds absolute paths and refuses to run: `idf.py fullclean` once.

## How it runs

Two pinned tasks:

- **`foc`** — core 1, priority 20, 100 µs period. `motor.loopFOC()` then `motor.move(target)`,
  paced by an `esp_timer` deadline rather than `vTaskDelay`, so the period does not round up to
  tick boundaries. It never blocks, which is why `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n`.
- **`console`** — core 0, priority 5. Parses one-letter commands off UART0.

Torque control is `foc_current`: the component's `LowsideCurrentSense` runs a real iq/id loop on
top of the phase currents. It samples by waiting on the next MCPWM full event, which is the one
instant all three low-side FETs are guaranteed on, and that wait is what sets the loop period
(see *Limits*).

The encoder is a `Sensor` implementation over SPI: the MT6816 returns 14 bits plus a parity bit
across two 16-bit frames, so `getSensorAngle()` reads reg 0x03 and 0x04 and checks parity,
counting errors rather than hiding them.

Shipped gains, all in `main/main.cpp`:

| Loop | Values |
| --- | --- |
| Current (iq/id) | P = 2.0, I = 100 |
| Velocity | P = 0.25, I = 1.0, LPF Tf = 0.03 |
| Position | P = 8, velocity limit 10 rad/s |

The current loop is the one worth explaining. The library's own bandwidth formula
(`P = L·2π·BW`, `I = R·2π·BW`) is unstable on this motor even at 20 Hz, because the sampling
delay eats the phase margin. Measured parameters are R = 5.563 Ω, L = 1.598 mH; a stability grid
found 2.0 / 100 as the usable fast point. Dropping to 0.2 / 20 gives a quieter hold (0.04°) but
a torque rise of 32 ms instead of 14 ms — the loop cannot be both quiet and fast while the sample
waits on the carrier.

## Serial commands

Type `h` for the short list.

| Command | Meaning |
| --- | --- |
| `e<0\|1>` | enable / disable the driver |
| `v<rev/s>` `t<rad/s>` | velocity target |
| `x<deg>` | relative position step |
| `n<volts>` | torque target in voltage mode |
| `p<> i<> k<>` | velocity P, velocity I, position P |
| `q<> u<>` | current loop P, current loop I |
| `o<> z<>` | current LPF, velocity LPF |
| `a<> l<> j<> w<>` | position velocity limit, voltage limit, current limit, velocity ramp |
| `c<0\|1>` | voltage or current torque control |
| `M` | modes, all gains, live iq/id/uq/ud |
| `s` | one state line |
| `r` `g` `C` | encoder counters, loop counters, current-sense state |
| `V` | standstill jitter, angle peak-to-peak plus iq range |
| `Y<rev/s>` | velocity step response: t10/t90, overshoot, steady-state mean and sd |
| `Z` | per-stage loop cost |
| `K` `B<hz>` | characterise motor, library bandwidth-based current tuning |
| `T` then `A` | 1 kHz on-chip trace, then dump |
| `R` | raw encoder words, before parity and bit shifting |
| `W[volts]` | apply a fixed phase voltage, then dump MCPWM timer and compare registers |
| `F` `I` | re-run `initFOC` (`I` disables the driver first) |
| `L` `P<pin>` `S<volts>` `D<volts>` | driver levels, GPIO drive, open-loop field, phase probe |

`V` exists because a serial log cannot show jitter: it is a few degrees at tens of Hz, and
polling `s` at ~16 Hz aliases it away.

## Measured

Loop rate is set by the current-sense wait, not by the 100 µs task period:

| Stage | Cost |
| --- | --- |
| Encoder SPI (2 frames at 16 MHz) | 53 µs |
| Low-side current sense | ~105 µs |
| Remaining FOC math | ~38 µs |

That lands at **~4 kHz** rather than the requested 10 kHz. With the shipped gains:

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

Two sampling alternatives were built and rejected; both are on side branches with the reasoning
in their commits. An ISR-timed sampler and a DMA (`adc_continuous`) sampler each reached
5.2 µs and 4.2 µs per read — the DMA one even lifted the loop to 10 kHz — but neither produced
currents trustworthy enough to close the loop. Continuous mode has no PWM trigger, so samples
are not guaranteed to land in the low-side window, and phase A/B are 12 µs apart. The blocking
wait buys correctness, not just latency.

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
