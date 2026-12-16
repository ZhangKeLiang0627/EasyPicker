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
| Current (iq/id) | P = 2.0, I = 100 |
| Velocity | P = 0.25, I = 1.0, LPF Tf = 0.03 |
| Position | P = 8, velocity limit 10 rad/s |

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

## Serial commands

`h` lists the short form.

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
| `s` `r` `g` `C` | state line, encoder counters, loop counters, current-sense state |
| `V` | standstill jitter, angle peak-to-peak plus iq range |
| `Y<rev/s>` | velocity step response: t10/t90, overshoot, steady-state mean and sd |
| `Z` | per-stage loop cost |
| `U` | per-task CPU share, per core |
| `K` `B<hz>` | characterise motor, library bandwidth-based current tuning |
| `T` then `A` | 1 kHz on-chip trace, then dump |
| `R` `W[volts]` | raw encoder words, MCPWM timer and compare registers |
| `F` `I` | re-run `initFOC` (`I` disables the driver first) |
| `L` `P<pin>` `S<volts>` `D<volts>` | driver levels, GPIO drive, open-loop field, phase probe |

`V` exists because a serial log cannot show jitter: it is a few degrees at tens of Hz, and
polling `s` at ~16 Hz aliases it away.

## Gripper protocol

The `Picker` branch adds a business layer on top of the tuning commands, same prefix style as
Dummy, sharing UART0: lines starting with `!` `#` `>` go to the business layer, everything else
still takes the tuning path above.

### Serial commands

| Command | Meaning | Reply |
| --- | --- | --- |
| `!START` | enable and hold the current angle (motion commands self-enable, so this is optional) | `Started ok` |
| `!STOP` | target = current angle, then disable (Dummy behaviour, jaws release) | `Stopped ok` |
| `!DISABLE` | disable the driver | `Disabled ok` |
| `>P[,I[,S]]` | move to opening `P`%, force `I` A (defaults to `force`), speed `S`% | `ok pos/contact <open> <iq> <err>` |
| `#GRIP [I]` | close, then hold once contact is detected | same |
| `#RELEASE` | open to the soft limit | same |
| `#HOME` | two-stage hard-stop calibration, result written to NVS | `ok homing` → `Homed ok <span> <open> <closed>` |
| `#STATUS` | state / object / opening / iq / temperature / fault | `ok <state> <obj> <open> <iq> <t> <fault>` |
| `#GETPOS` | opening and current angle | `ok <open> <deg>` |
| `#FORCE [A]` | convert current to grip force (N), defaults to `force` | `ok cur=<A> force=<N>` |
| `#CONFIG` `#PARAM` | full parameter table | `ok cal=.. open=.. closed=.. …` |
| `#PARAM <k> <v>` | set one parameter (RAM only) | `ok <k>=<v>` |
| `#SAVE` `#RESET` | persist to NVS / restore defaults | `Saved ok` `Reset ok` |
| `#NODE` | node id from the DIP switch | `ok node=N` |
| `#CAN [id]` | status / switch node and restart TWAI at runtime (**volatile**, reverts to the DIP value on boot) | `ok can run=.. busoff=.. node=.. rx=.. tx=.. err=.. rej=.. short=..` |
| `#LED r,g,b` / `#LED 0` | lock a colour manually / hand back to the state machine | `ok led manual` `ok led auto` |
| `#IMU` `#IMUREG` `#TAP` | attitude / raw registers / tap | `ok imu=…` `ok tap` `ok still` |
| `#TEMP` | NTC temperature / divider millivolts / resistance | `ok temp=<C> mv=<mV> ohm=<Ω>` |

`#STATUS` values: state `0 disabled 1 idle 2 closing 3 contact 4 holding 5 opening 6 fault`;
obj `0 moving 1 contact-open 2 contact-close 3 atTarget`; fault `0x00 none 0x08
overtemperature 0x09 command timeout 0x0A undervoltage 0x0C internal 0x0D encoder 0x0E
overcurrent`. `#PARAM` keys: `force maxcur stallcur speed hold polar backlash kt radius node led`.
`stall` in `#CONFIG` is the force floor: anything smaller is raised to it, so the rack is not
mistaken for "blocked" in its low-speed stick-slip region.

`hold` is the holding force as a fraction of the commanded force, **default 1.00** (hold pushes as
hard as the closing move). The rack does not self-lock, so the holding torque has to carry the
object's reaction force; dropping it to 0.6 lets the jaws back off under load until lifting the
gripper makes the object slide out.

Idle (`state=1`) has two flavours: **at a travel endstop the driver is switched off**, in mid-travel
it holds with a low current.

An endstop is a mechanical stop, the mechanism is already blocked and needs no torque. 400 ms after
arriving the driver is disabled; the encoder keeps being read (cutting the bridge does not stop the
sensor), so a deviation of more than `2°` lasting 150 ms powers the bridge back up and pulls the jaws
home. Measured, the raw encoder count does not move by a single LSB once parked, whereas holding with
the loop closed lets the rack creep back and forth by `0.3–1.2°` on the static-friction boundary —
that creep is the granular judder you can feel at rest. If the rack springs back and wakes the motor
right away (common at the closed end), this idle period gives up on parking and stays energised
instead of switching on and off in a loop.

Mid-travel cannot be parked (the rack would back off about 8 % of travel), so the guard runs there:
current limit `0.08 A` with the target frozen at the stopping angle. Static friction is much larger
than sliding friction, so after the jaws are pushed off that angle by hand the small current often
cannot break away and the jaws sit halfway — "it only springs back if I crack it open a little
first". The guard raises the limit to `0.30 A` (clamped by `maxcur`) as soon as the deviation exceeds
`1.5°`, pulls back to within `0.8°`, then drops again; if it moves nothing for 600 ms (held by a hand
or jammed against a workpiece) it rests for 5 s before retrying, and after 3 failed pulls it accepts
the position as the new reference instead of kicking forever.

Thermal guard: derating starts at 55 °C, reaches 35 % at 80 °C, and at 85 °C the firmware latches
`0x08`, stops the job and disables the driver. The NTC sits on `GPIO10` (ADC1_CH9) with a 3.3 kΩ
pull-up, 10 kΩ at 25 °C, Beta 3380.

The third field of a `>` reply is the **remaining angle** (signed). Over a short travel the
position loop has steady-state error near the dead point, so "arrived" and "blocked" can only be
told apart by a motionless window; exposing the residual lets the caller decide.

### CAN bus

`StdId = (node << 7) | cmd`, 1 Mbps, little-endian floats, `data[4]` as the done flag. 0x01–0x7F
mirror Dummy command for command; 0x30 onwards is the gripper extension. The node id comes from a
three-bit DIP switch as `id = value + 1`, so any id 1–8 answers on the bus — no id is refused.
Ids 1–6 are the arm joint ids, so a gripper sharing a bus with an arm should be set to 7 or 8;
otherwise two nodes answer the same address and the replies collide.

Every node also answers `node = 0` (broadcast), so a host can discover it without knowing its id.
Broadcast frames are whitelisted, not blanket-accepted: `0x05`/`0x06`/`0x07` (motion), `0x30`/`0x31`
(grip/release), `0x21`–`0x24` (queries) always pass, `0x01` passes only with value `0` (stop), and
everything else — `0x02`, `0x11`, `0x12`–`0x1B`, `0x32`, `0x33`, `0x7E`, `0x7F` — is dropped and
counted in `rej=` instead. A rejected broadcast is never answered: replying would make every node on
the bus answer at once, and it does not count as "host alive" for the silence watchdog.

`0x33` is excluded from broadcast on purpose: it pushes an 8-byte event frame, so a broadcast would
make every gripper transmit simultaneously. It stays available as a unicast query.

Commands that carry a payload (`0x01` `0x03` `0x04` `0x05` `0x06` `0x07` `0x11` `0x12`) require
`DLC >= 4`. A short frame is dropped and counted in `short=` rather than decoded from zeroed bytes —
otherwise a device sending an empty frame would look like `0x05 rev=0` (full open) or `0x01 stop`.

| cmd | Meaning | cmd | Meaning |
| --- | --- | --- | --- |
| `0x01` | enable / disable | `0x21` | read current |
| `0x03` | set force | `0x22` | read velocity |
| `0x05` `0x06` `0x07` | set position (immediate / timed / current-limited) | `0x23` | read position |
| `0x11` | set node id | `0x24` | read offset |
| `0x12` | set current limit | `0x30` | grip |
| `0x7E` `0x7F` | restore defaults / reboot | `0x31` `0x32` `0x33` | release / home / status event |

`0x33` is not a plain query: whenever state, object status or fault code changes the firmware
pushes an 8-byte frame `state obj cal fault open current(mA, int16) temp`.

The CAN silence timeout only faults (`0x09`) when the link drops **mid-move**: 1 s without a frame
addressed to this node disables the driver and latches the fault. It is deliberately not checked
while idle or holding — otherwise a host that stops streaming would drop whatever the jaws hold.

Serial and CAN are not arbitrated; whichever arrives is executed. The node id is owned by the DIP
switch: both `#CAN <id>` and CAN `0x11` are volatile overrides that revert on reboot.

`#HOME` persists the calibration but deliberately writes `maxcur` back to its default instead of the
live value. The runtime current limit is something a host tunes per session (the Dummy host's
SAFE LIM button writes `0x12`), and `#HOME` used to bake whatever limit was in effect into NVS — a
single SAFE LIM press followed by any home left the gripper permanently capped at 0.30 A, which is
below the rack's break-away torque and looks like "the motor has stopped working". Use `#SAVE` if
you really want the current limit persisted.

### Frame of reference and calibration

Calibration values must **not** be stored as multi-turn shaft angles. The MT6816 is a single-turn
absolute encoder and `full_rotations` starts at zero on every boot, so `shaft_angle` always lands
back in `[-180, 180]`. Storing values like `open=301.7 / closed=90.9` from the multi-turn frame
shifts the whole scale by 360° after a reboot, and the opening percentage gets clamped to 0% and
100% — it looks like the gripper arrived when it has not.

The fix stores the reference alongside: `referenceDeg` records the raw angle at the **open
mechanical hard stop**, and `motorDeg()` returns `wrap(raw - referenceDeg)` into a travel window
of `[min(0,span) - 20, +360)`. The window is 360° wide and fully contains the 210.7° travel, so
physical position maps one-to-one onto travel coordinate regardless of the multi-turn counter.
Commands are converted back to the raw frame by increment (`raw + (target - current)`) rather than
by picking the nearest 360° equivalent: with more than 180° of travel, "nearest" drives the motor a
full turn the wrong way into the opposite hard stop.

Grip force is computed from `kt` (N·m/A) and `radius` (mm); `#FORCE` reports it in newtons. With
`kt=0.0764` (the 2808 with KV125) and `radius=4.0`, 0.30 A is about 5.7 N — set `radius` to the real
pinion pitch radius.

Measured travel is **212.5–217.1°** across repeated homes (`open=0.0`, closed positive, open on the
low-angle side). The spread is the honest number: home repeatability is only ±5°, because the rack
seats into its hard stop over a couple of hundred milliseconds and the stall window closes while it
is still creeping. Anything that needs absolute travel (opening percentage) inherits that ±2% error,
so re-home after changing the mechanics rather than trusting a stored span. The rack has a tight
spot mid-travel and stalls below 0.10 A, so long moves are boosted to 0.90 A (clamped by `maxcur`) and the
last 12% of travel falls back to the commanded force to avoid overshooting the grip.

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
