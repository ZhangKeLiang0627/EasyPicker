# EasyPicker on ESP-IDF

An alternative to the PlatformIO/Arduino build at the repository root. It uses the
official [`espressif/esp_simplefoc`](https://components.espressif.com/components/espressif/esp_simplefoc)
component on ESP-IDF 5.4.1, keeping custom code to a minimum so the result can act as a
reference for the hand-tuned loops in the Arduino build.

Both builds coexist; this directory is the only difference.

## Requirements

- ESP-IDF **5.4.1** (the component declares `idf >= 5.0`)
- FreeRTOS tick **must be 1000 Hz**; `sdkconfig.defaults` already sets it

## Build

The environment needs three variables exported before `idf.py` will run. On this machine:

```powershell
$env:IDF_TOOLS_PATH       = "D:\Programs\Espressif\v5.4.1"
$env:IDF_PYTHON_ENV_PATH  = "D:\Programs\Espressif\v5.4.1\python_env\idf5.4_py3.11_env"
$env:ESP_IDF_SHELL        = "powershell.exe"   # export.ps1 otherwise sees "powershell.EXE"
. D:\Programs\Espressif\v5.4.1\frameworks\esp-idf-v5.4.1\export.ps1
```

`ESP_IDF_SHELL` matters: the export script derives the shell name from the parent process
and gets `powershell.EXE`, which is not in its allowed list.

Then:

```powershell
idf.py -p COM11 flash      # flash over USB-Serial/JTAG
idf.py -p COM4 monitor     # console is on UART0
```

Flashing and the console use different ports: the ROM loader answers on the USB
Serial/JTAG port, while `printf`/`ESP_LOG` go to UART0.

## Layout

| File | Purpose |
| --- | --- |
| `main/main.cpp` | motor/driver/sensor setup, FOC task, serial commands |
| `main/mt6816_sensor.cpp` | MT6816 14-bit encoder as a SimpleFOC `Sensor` |
| `sdkconfig.defaults` | tick rate, target, watchdog, console |

## Serial commands

Same idea as the Arduino build but far smaller:

| Command | Meaning |
| --- | --- |
| `e<0\|1>` | enable / disable |
| `v<rev/s>` | velocity target |
| `t<rad/s>` | velocity target, rad/s |
| `x<deg>` | position step, relative |
| `n<volts>` | torque target (voltage mode) |
| `p<> i<> k<>` | velocity P, velocity I, position P |
| `q<> u<>` | current loop P, current loop I |
| `o<> z<>` | current LPF, velocity LPF |
| `a<> l<> j<> w<>` | position velocity limit, voltage limit, current limit, velocity ramp |
| `c<0\|1>` | switch between voltage and current torque control |
| `M` | **motion mode, torque mode, all loop gains, live iq/id/uq/ud** |
| `V` | standstill jitter: angle peak-to-peak plus iq/uq range |
| `Y<rev/s>` | velocity step response: t10/t90, peak overshoot, steady-state mean and sd |
| `Z` | per-stage loop cost, PWM carrier, ADC timing |
| `K` | characterise motor (measures R and L) |
| `B<hz>` | library bandwidth-based current tuning (needs a fresh `loopfoc_time_us`) |
| `T` then `A` | 1 kHz on-chip trace capture, then dump |
| `s` | state line |
| `r` | encoder counters and loop rate |
| `I` | re-run `initFOC` |
| `W<volts>` | dump MCPWM timer and compare registers |
| `P<pin>` | raw GPIO drive test |
| `S<volts>` | open-loop rotating field, reports encoder travel |
| `D<volts>` | static phase-A probe |
| `L` | driver state, nSLEEP and nFAULT levels |

## Where the loop time goes

`Z` reports the cost breakdown. With current sensing enabled the loop runs at ~4 kHz,
not the 10 kHz the task period asks for:

| Stage | Cost |
| --- | --- |
| Encoder SPI (2 frames, 16 MHz) | 53 µs |
| Low-side current sense | 104 µs |
| Remaining FOC math | 41 µs |
| **Total** | **~200 µs** |

**The encoder SPI cost is almost all driver overhead, not transfer.** Two 16-bit frames
plus 12 clocks of CS setup/hold is only 2.75 µs at 16 MHz, yet the call measures 53 µs.
Going from 10 MHz to 16 MHz — the MT6816's rated maximum — saved just 2.4 µs (55.1 → 52.7),
which confirms it: ~50 µs is `spi_device_polling_transmit()` bookkeeping (bus lock, queue,
descriptor setup). Cutting it further means writing the SPI registers directly instead of
going through the driver.

The 104 µs is not the ADC itself. The library's low-side path waits for the *next* MCPWM
full event before sampling, so it always pays close to one PWM period. `min 97 µs` across
500 reads confirms it is a wait, not a timeout (the timeout is 200 µs and only shows up in
the max).

**`driver.pwm_frequency` is ignored.** The component computes `period_ticks` from the
compile-time macro `_PWM_FREQUENCY`, so setting the member has no effect; the carrier stays
at its 20 kHz default (≈10 kHz actual). Raising it needs a component patch, and it trades
directly against the low-side window: at duty 0.6 a 20 kHz carrier leaves only ~20 µs for a
two-channel conversion.

The practical consequence: the current loop cannot be tuned for both quiet standstill and
fast torque. See below.

## Gains: two working points

The library's own bandwidth formula (`P = L*2π*BW`, `I = R*2π*BW`) is **unstable here even
at 20 Hz** — measured 52° of standstill jitter — because the sampling delay eats the phase
margin. Measured motor parameters, from `motor.characteriseMotor()`: **R = 5.563 Ω,
L = 1.598 mH**.

A stability grid (angle peak-to-peak at standstill, 3 repeats each) found the real limits:

| | I=20 | I=100 | I=300 | I=700 |
| --- | --- | --- | --- | --- |
| P=0.2 | 0.00-0.22° | 102° | 94° | 52° |
| P=0.5 | 3.2° | **56° unstable** | 88° | 51° |
| P=1.0 | 6.8° | 0.18-0.35° | 78° | 45° |
| P=2.0 | 0.44° | **0.57-0.70°** | 5.9° | 38° |
| P=3.0 | 0.64° | 0.48° | 1.4-15.6° | 32° |

Two usable points, and the choice is a real trade-off:

| | Quiet hold (0.2 / 20) | Fast response (2.0 / 100, shipped) |
| --- | --- | --- |
| Standstill angle p-p | **0.04°** | 0.35-0.75° |
| Velocity step t90 | 32 ms | **14 ms** |
| Velocity step overshoot | +80 % | +73 % |
| Steady-state ripple | 8-10 % | **2-5 %** |

`q` and `u` switch between them at runtime.

## Gains that actually work

The library defaults for the current loop (**P = 3, I = 300**) are far too aggressive
for this motor. Combined with the low-side sampling delay they form a limit cycle that
is invisible on the serial log but clearly felt by hand. Measured angle peak-to-peak
while holding position:

| iq P | iq I | angle p-p | iq swing |
| --- | --- | --- | --- |
| 3.0 | 300 | 1.54° | ±150 mA |
| 1.0 | 100 | 2.40° | ±210 mA |
| 0.5 | 50 | 1.14° | ±80 mA |
| **0.2** | **20** | **0.044°** | **±5 mA** |
| 0.1 | 10 | 0.022° | ±5 mA |

`0.2 / 20` is shipped. With it:

| Check | Result |
| --- | --- |
| Standstill, position hold | 0.35-0.75° p-p, iq within ±45 mA |
| Velocity step 1 rev/s | t90 14 ms, +73 % overshoot |
| Velocity 0.3 / 1.0 / 2.0 rev/s | ripple 5 / 4 / 2 %, zero reverse, zero stalls |
| Position steps ±30°, +90°, +5° | error ≤ 1.4° |

`V` exists because a serial log cannot show this: the jitter is a few degrees at tens of
Hz, and polling `s` at ~16 Hz both aliases it and misses the spikes. `V` runs the real
loop and reports peak-to-peak from raw samples.

## Notes that cost time to find

**MT6816 needs CS setup/hold time.** With `cs_ena_pretrans = 0` the first bit after CS
assertion was sampled too early, so the angle MSB read back as zero — the angle appeared to
jump 180° and `initFOC()` failed with `zero_elec = -12345`. Setting `cs_ena_pretrans` and
`cs_ena_posttrans` to 16 clocks fixed it; parity errors went to zero. The clock is 4 MHz so
those 16 cycles cost only 4 µs per frame and the FOC loop still runs at 10 kHz.

**SPI byte order.** The IDF SPI driver sends `tx_buffer` byte by byte, so a `uint16_t`
command word goes out little-endian first. The frames must be built as explicit
`uint8_t[2]` arrays, unlike Arduino's `transfer16()`.

**Do not suspend the FOC task mid-cycle.** Suspending it while a polling SPI transaction is
in flight leaves the driver stuck and every later read fails. Use a pause flag the loop
checks instead.

**nSLEEP reads back as 0 when the pin is output-only.** `pinMode(pin, OUTPUT)` leaves the
input path disabled, so `gpio_get_level()` always returns 0 and looks like the driver is
asleep. Reconfigure as `GPIO_MODE_INPUT_OUTPUT` before reading.

**The FOC loop overwrites open-loop tests.** `motor.move()` runs every 100 µs, so a static
or sweeping voltage written from the console is immediately replaced. Open-loop probes must
pause the loop first.

**Idle watchdog on core 1.** The FOC task never blocks, so it starves the idle task and
trips the task watchdog. `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n` is set for that
reason; it is intentional, not a workaround for a hang.
