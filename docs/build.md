# Build and upload

## Arduino IDE

Open [firmware/probe_rx/probe_rx.ino](../firmware/probe_rx/probe_rx.ino).
Select **ESP32 Dev Module**, with **esp32 by Espressif Systems 3.3.12**.
These settings are for the classic ESP32-WROOM. ESP32-C3 and S3 boards need different settings.

Required libraries:

| Library | Tested version |
|---|---:|
| Adafruit GFX Library | 1.13.0 |
| Adafruit ST7735 and ST7789 Library | 1.12.0 |
| Adafruit BusIO | 1.17.4 |

The sketch configures CC1101 directly through SPI; no separate CC1101 library is needed. UART is **115200 baud**. Replace COM4 in the examples with your board's serial port.

## Arduino CLI / PowerShell

From the repository root, with arduino-cli in PATH:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Install
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Port COM4
```

For a CLI outside PATH, add `-ArduinoCli .\tools\arduino-cli.exe`. The first command installs the specified versions and builds. The second builds and uploads. Close any serial monitor before uploading. Output files go to `build/esp32/`, which Git ignores.

The P3-era firmware was built and uploaded to the breadboard prototype. The current firmware (with the P4 output guard and decoder changes) has not yet been compiled with arduino-cli.

## Station sketch (CC1310 probe)

[firmware/station/station.ino](../firmware/station/station.ino) is the station for the CC1310 probe board described in [probe-link.md](probe-link.md). It uses the same board, core, libraries, wiring and partition layout as `probe_rx`, with the CC1101 in packet mode. GDO0 (GPIO26) signals the start and end of each packet. Build it with `-Sketch station`:

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Sketch station
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\build.ps1 -Sketch station -Port COM4
```

Output goes to `build/esp32-station/`. Without `-Sketch`, the script still builds `probe_rx` into `build/esp32/`. The station stores probe update bundles (`probe_bundle.bin`) raw in the `spiffs` partition, so it uses no file system. Upload a bundle on the service page, which runs after power-up until the probe is heard and in service mode (hold the probe contact closed for 1 minute; see [service mode](wifi-update.md#cc1310-station-service-mode)). Over UART, `probe help` lists the probe commands; [probe-link.md](probe-link.md#link-and-outputs) describes them.

The station logic (`StationLink.h`, `ProbeBundleStore.h`), the CC1101 register table and SPI helpers and the station's radio task (`Cc1101Packet.h`) have host tests: `tests/station_link_wasm.cpp` and `tests/cc1101_regs_wasm.cpp`. The sketch builds with arduino-cli (ESP32 core 3.3.12) and runs on the ESP32 + CC1101 prototype; see [testing status](validation.md#cc1310-probe-bench-run).

The CC1310 probe firmware is built with GNU make and the TI CC13x0 SDK; see [firmware/probe_cc1310/README.md](../firmware/probe_cc1310/README.md).

## Wi-Fi updates

The sketch includes a 4 MB partition layout with two 1920 KiB application slots. Install it over USB first. Later, upload `build/esp32/probe_rx.ino.bin` through the [service page](wifi-update.md). The station uses the same layout; upload `build/esp32-station/station.ino.bin` in service mode.

## Firmware images

Prebuilt firmware images are not distributed. Build the firmware from source using the commands above.

## Host tests

Use Python 3.12 and [requirements-dev.txt](../requirements-dev.txt):

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe scripts\test.py
```

Pixel comparison tests need the Adafruit GFX 1.13.0 source. The runner searches normal Arduino library locations; alternatively pass `--gfx .\libraries\Adafruit_GFX_Library`. Without it the runner stops; `--no-display` skips only the display test, with a message.

Add `--assets` to regenerate the images. Tests run without connected hardware and do not flash the board. Reports go to `build/tests/`.

See [testing](validation.md) for what the tests cover and what still needs checking.
