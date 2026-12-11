# ESP32-CYD BMS Display

A cheap-and-comfy **read-only BMS dashboard** that runs on a ~$21 Sunton "Cheap Yellow Display" (ESP32 + 480×320 touch LCD — [Amazon](https://s.wltechblog.com/Rvs5h)) and speaks to your battery's Bluetooth link **directly** — no phone app, no Pi, no cloud. One firmware supports **two protocol families with autodetection**, so the same image works on different BMS units at different sites:

* **JK-BMS** (JK Inverter BMS / JK02Y-class: `JK_BD6A20S10P` and friends) — BLE service `FFE0`
* **JBD clones / "GQ1"** (the ubiquitous `DD A5` protocol family, service `FF00`)

![display](docs/dashboard.png)

## What it shows

* **Pack voltage** (V) — from the BMS's own measurement (JK transmits it in the cells frame; for older JK firmwares that don't, it falls back to the cell sum, which is what the official app computes too)
* **Power** (W) with charge/discharge direction arrow and color (green IN / orange OUT / yellow IDLE)
* **State of charge** (%) plus `remaining/nominal Ah` from the BMS's real coulomb counter — not a voltage estimate
* **Per-cell voltages** (mV) with bar graph, **delta**, min/max highlighting: exactly one green (highest) and one blue (lowest) cell — deterministic, no flicker even when the pack is balanced to within a few mV
* **Temperatures** (2 probes), live/red-green status LED, uptime clock

## Features

* **Autodetect** — probes for the JK `FFE0` service and the JBD-family `FF00` service on first connect and binds the right driver; no configuration
* **Interactive BLE scan picker** — tap the `SCAN` button (top-right) to list nearby BMS-class devices and bind one permanently (stored in NVS); the device releases the current BMS politely before scanning
* **One handshake, then listen** — JK BMS units *stream* continuously after a single `init` + one data request (mirroring the official app exactly). No polling. (Polling a streaming BMS is redundant traffic — and on some JK hardware revisions every request frame makes the BMS's buzzer chirp!)
* **Robust stream reassembly** — JK frames arrive as UART-stream fragments across BLE notifications with `AT\r\n` keepalives interleaved; frames are only accepted when the checksum validates, partial tails are carried across notifications
* **Self-healing** — hardware task watchdog covering *all* tasks for their whole lifetime (any hang → panic → reboot ≤60s), controller-wedge recovery (3 blind scans or 3 refused connects → controlled reboot), UI-freeze monitor, cold-start stream kick
* **Touch calibration** persisted in NVS (runs once on first boot; recalibrate via serial `cal`)
* Serial console at 115200 with live `[DATA]` telemetry dumps every 10s for headless verification

## Hardware

* **Display:** Sunton ESP32-3248S035 ("Cheap Yellow Display", CYD, ~$21 — [Amazon](https://s.wltechblog.com/Rvs5h)) — ESP32-WROOM + ILI9488 320×480 SPI + XPT2046 resistive touch
* Should work on sibling CYD variants with a `User_Setup.h` tweak (see [TFT_eSPI config](#tft_espi-config))
* Any BMS reachable by BLE: **JK-BMS** (built-in radio or the common ESP32 BLE-UART bridge modules — the dashboard talks to both) and **JBD-protocol clones** ("GQ1" units)

## Building

Install [arduino-cli](https://arduino.github.io/arduino-cli/), then:

```bash
arduino-cli core install esp32:esp32
arduino-cli lib install TFT_eSPI
```

Copy `User_Setup.h` from this repo over the library's default:

```bash
SKETCH=$HOME/Arduino/libraries/TFT_eSPI
cp User_Setup.h "$SKETCH/User_Setup.h"    # ILI9488 + XPT2046 pin map for the 3248S035
```

Compile (BLE + the TFT stack will not fit the default 1.2MB app slot — use the huge_app partition table):

```bash
arduino-cli compile --fqbn "esp32:esp32:esp32:PartitionScheme=huge_app" cyd_unified
```

Upload and go — first boot runs a 4-corner touch calibration, then it starts scanning for your BMS and never stops retrying:

```bash
arduino-cli upload -p /dev/ttyUSB0 --fqbn "esp32:esp32:esp32:PartitionScheme=huge_app" cyd_unified
arduino-cli monitor -p /dev/ttyUSB0 -c baudrate=115200
```

Expect a boot sequence like this on serial:

```
[TOUCH] calibration loaded from flash
[UI] static frame drawn
[SYS] unified firmware v11: GQ1+JK autodetect, TWDT, circuit breaker, stream reassembly
[BLE] attempt: scanning for <MAC>
[BLE] BMS seen (rssi -61) — connecting
[BLE] connected
[DRV] autodetect: JK-BMS (FFE0/FFE1)
[BLE] stream stalled — 0x96 kick        (once, on cold start)
[DATA] I=+14.66A V=53.86V SOC=93% 261.6/280Ah cells=16 3364..3368mV
```

### TFT_eSPI config

`User_Setup.h` in this repo is the proven config for the ESP32-3248S035:

* `ILI9488_DRIVER`, 320×480, rotation 1 (landscape)
* SPI pins MOSI 13 / MISO 12 / SCLK 14 / CS 15 / DC 2 / RST -1, backlight 27
* `TOUCH_CS 33` for the XPT2046 (MISO 12 **must** be defined or touch reads nothing)

If your CYD is a different variant (ST7796S panels are common), change the driver define and resolution — everything else stays.

## Binding a different BMS

Tap **SCAN** (top-right). The dashboard drops its current BLE link, runs a 4-second scan, and lists what it found (likely-BMS devices highlighted). Tap one to bind it permanently in NVS, or CANCEL to keep the current device. `Preferences → bms/mac` holds the binding; remove the key to reset to the compiled-in default.

## Protocol notes (the stuff that cost us hair)

Everything below was verified against real hardware with packet captures, not read off wiki pages — details differ from the commonly-circulated JK/JBD documentation in ways that matter.

### Both drivers

* **Positives = charging.** Current sign convention normalized across drivers.

### JK-BMS (FFE0/FFE1)

* The BMS **streams**: after `init (0x97)` + a single `data request (0x96)`, 300-byte `0x9001/0x9002` frames arrive continuously (~1Hz each) interleaved with `AT\r\n` UART keepalives. **Do not poll.** The official app sends exactly one 0x96 at connect and then just listens — its handshake is `0x97` + `0x96` and nothing else.
* Frames are checksummed (`sum of all bytes except the last == last byte`); BLE fragments are reassembled until a frame validates.
* `0x9001` is a **static settings snapshot** (live-diff across captures shows zero changing fields) — only the temperature fields are read from it.
* **All live data lives in `0x9002`**: cell mV (offset 6), pack voltage mV (offset 150), power mW (offset 154), current mA signed (offset 158), remaining mAh (offset 174), nominal mAh (offset 178). SOC = remaining/nominal, same units, same frame.
* Pack voltage: recent JK firmwares transmit it (offset 150); older ones don't — the app computes it from the cell sum, and so do we as fallback.
* The BLE link is **single-client**: while the dashboard holds it, your phone app can't connect (and vice versa). The BMS beeps once per new BLE client — the dashboard connects exactly once per session.
* History/identity frames (`0x9003`) carry model, firmware, hardware revision and serial.

### JBD / GQ1 (FF00)

* Classic `DD A5 03/04` register reads at a paced 8-second cycle, response frames `DD … 77`.
* The unit needs a "primer" read sequence after connect before it warms up to conversation; handled with the cold-shoulder retry the GQ1 firmware has soak-tested for months.
* Cell-frame pack voltage is computed as the cell sum; register `0x03` provides current, SOC, capacity, temperatures, FET/balance/protection bits.

## Serial commands

* `scan` — same as tapping the button
* `cal` — re-run touch calibration
* `ri` — re-init display (recovers a corrupted panel without touching the BLE session)

## Limitations / known good

* Read-only **by design** — the dashboard never writes a setting to the BMS. Config, password and calibration stay on the BMS and in your app.
* Developed and live-tested against: `JK_BD6A20S10P` (fw 17.05, hw 17A, 16S LiFePO4 280Ah) and a JBD-protocol "GQ1" 4S unit. Other JK variants (LTO 22S/32S cell counts) will need the `nCells` constant adjusted.
* The 3248S035's touch controller is on the shared SPI bus; heavy display redraws can momentarily slow touch response. This is cosmetic.

## Credits & provenance

* Built on the [TFT_eSPI](https://github.com/Bodmer/TFT_eSPI) library by Bodmer.
* BLE stack: the Arduino-ESP32 bundled Bluedroid `BLEDevice` API.
* GQ1/JBD driver: ported verbatim from a year-long-soak private firmware (checksum quirk, SOC quirk and primer quirk preserved).
* JK driver: reverse-engineered from live packet captures + the official Android app's own decompiled frame maps, then re-validated against a real 16S pack at two operating points. If your JK firmware revision differs, the offsets in `jkApplyFrame()` are the ones to re-verify (see the protocol notes above for the method: capture, live-diff across frames, anchor against known pack values).

## License

GPL-2.0 — see [LICENSE](LICENSE).
