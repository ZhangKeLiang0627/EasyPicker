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
| `T` then `A` | 1 kHz on-chip trace capture, then dump |
| `s` | state line |
| `r` | encoder counters and loop rate |
| `I` | re-run `initFOC` |
| `W<volts>` | dump MCPWM timer and compare registers |
| `P<pin>` | raw GPIO drive test |
| `S<volts>` | open-loop rotating field, reports encoder travel |
| `D<volts>` | static phase-A probe |
| `L` | driver state, nSLEEP and nFAULT levels |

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
| Standstill, velocity mode | 0.18° p-p, iq within ±12 mA |
| Standstill, position hold | 0.04-0.22° p-p |
| Position steps ±30°, +90° | error ≤ 0.8° |
| Velocity 0.3 / 1.0 rev/s | mean error 0.2 %, ripple 7-9 % |
| Reverse motion or stalls while running | none observed in 1 kHz traces |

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
