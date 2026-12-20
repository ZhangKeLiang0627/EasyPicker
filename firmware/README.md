# EasyPicker firmware

An ESP-IDF application for a single BLDC axis on an ESP32-S3. Project overview, hardware
table, gains, measurements, limits and serial commands are in the
[root README](../README.md) — this file only covers what is specific to this directory.

## Layout

| Path | Purpose |
| --- | --- |
| `main/main.cpp` | telemetry, IMU / power / CAN / BLE wiring, UART task, startup |
| `components/picker_encoder/` | MT6816 14-bit encoder as a SimpleFOC `Sensor` |
| `components/picker_motor/` | driver / motor setup, FOC task, serial debug commands |
| `main/idf_component.yml` | `espressif/esp_simplefoc` 1.4.2 |
| `sdkconfig.defaults` | target, flash, PSRAM, 1 kHz tick, watchdog |
| `CMakeLists.txt` | project entry |

## Build

Run from this directory:

```sh
idf.py set-target esp32s3     # first time only
idf.py build
idf.py -p COMx flash
```

`build/` records absolute paths, so after moving or renaming this directory, `idf.py fullclean`
once before building again.

On this machine `export.ps1` needs three variables first, because it derives the shell name from
the parent process and gets `powershell.EXE`, which it rejects:

```powershell
$env:IDF_TOOLS_PATH      = "D:\Programs\Espressif\v5.4.1"
$env:IDF_PYTHON_ENV_PATH = "D:\Programs\Espressif\v5.4.1\python_env\idf5.4_py3.11_env"
$env:ESP_IDF_SHELL       = "powershell.exe"
. D:\Programs\Espressif\v5.4.1\frameworks\esp-idf-v5.4.1\export.ps1
```

Flashing and the console use different ports: the ROM loader answers on USB Serial/JTAG, while
the console is on **UART0** at 115200.

## sdkconfig.defaults

| Setting | Why |
| --- | --- |
| `CONFIG_FREERTOS_HZ=1000` | the component needs a 1 kHz tick or the motor misbehaves |
| `CONFIG_SPIRAM` octal at 80 MHz | ESP32-S3 N16R8 |
| `CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n` | the FOC task never blocks, so the core-1 idle task would starve the watchdog. Intentional, not a hang workaround |
| `CONFIG_ESP_CONSOLE_UART_DEFAULT` | console on UART0 at 115200 |
