# SafeStep

SafeStep is an ESP32-S3 smart assistance device with environmental sensing,
fall/SOS controls, flash history logging, MQTT telemetry, an LCD status display,
colour-based fire detection on JPEG photos, and a web dashboard (`dashboard/index.html`).

## Requirements

- ESP-IDF 6.0 or newer
- ESP32-S3 board with 8 MB flash and PSRAM (tested with 2 MB quad PSRAM)
- ESP-IDF component dependencies declared in `main/idf_component.yml`
  (downloaded automatically by the component manager on the first build)

`sdkconfig.defaults` sets the target, 8 MB flash, the custom partition table
(`partitions.csv`) and quad PSRAM. If your module has **octal** PSRAM (N8R8/N16R8), replace
`CONFIG_SPIRAM_MODE_QUAD=y` with `CONFIG_SPIRAM_MODE_OCT=y`. These defaults only
apply when no `sdkconfig` exists yet; run `idf.py fullclean` and delete
`sdkconfig` after changing them.

## Configuration

Run `idf.py menuconfig` and set the values under **SafeStep Configuration**:

- Wi-Fi SSID and password
- MQTT broker URI, optional username/password
- MQTT topic prefix (default `safestep`)

> The default broker `broker.hivemq.com` is public: anyone can read the
> telemetry and send commands or images to the device. Use your own broker,
> or at least a unique topic prefix, for anything beyond a demo.

## Getting started (no Docker needed)

### 1. Install ESP-IDF (once)

Install ESP-IDF **v6.1.1** (any 6.x works) with one of these:

- **Windows:** the [ESP-IDF Windows installer](https://dl.espressif.com/dl/esp-idf/).
  It adds an **ESP-IDF PowerShell** / **ESP-IDF CMD** shortcut to the Start menu.
- **Linux / macOS:** follow
  [Espressif's install guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/linux-macos-setup.html):
  ```sh
  git clone -b v6.1.1 --recursive https://github.com/espressif/esp-idf.git ~/esp/esp-idf
  cd ~/esp/esp-idf && ./install.sh esp32s3
  ```
- **VS Code:** the *ESP-IDF* extension (`espressif.esp-idf-extension`) can
  install it for you: Command Palette → **ESP-IDF: Configure ESP-IDF Extension**.

Every new terminal must have the ESP-IDF environment loaded, or `idf.py` is not
found:

- Windows: open the **ESP-IDF PowerShell** shortcut (or run `export.ps1` from the ESP-IDF folder)
- Linux / macOS: `. ~/esp/esp-idf/export.sh`

Check it with `idf.py --version`.

### 2. Get the code

```sh
git clone <repo-url>
cd smartdevice
```

### 3. Configure Wi-Fi and MQTT

```sh
idf.py menuconfig
```

Set the values under **SafeStep Configuration** (see above), then save with `S` and quit with `Q`.

### 4. Build, flash and watch the logs

Plug in the ESP32-S3 over USB and find its port: **Device Manager → Ports
(COM & LPT)** on Windows (for example `COM6`), `ls /dev/ttyUSB* /dev/ttyACM*` on
Linux, `ls /dev/cu.usbmodem*` on macOS.

```sh
idf.py build
idf.py -p <PORT> flash monitor
```

The first build downloads the managed components and takes a few minutes.
Quit the monitor with `Ctrl+]`. If flashing does not start, hold **BOOT**, press
**RESET**, then release **BOOT** and try again.

### 5. Open the dashboard

In a second terminal (Python only, no ESP-IDF needed):

```sh
python -m http.server 8765 --directory dashboard
```

Browse to http://localhost:8765. It reaches the device through the MQTT broker,
so the board and the browser need internet access.

### VS Code tasks

From an ESP-IDF terminal, `code .` opens the project with `idf.py` on the PATH.
**Terminal → Run Task** then offers:

| Task | Does |
|------|------|
| SafeStep: Build | `idf.py build` (also `Ctrl+Shift+B`) |
| SafeStep: Flash and Monitor | asks for the port, then `idf.py -p <PORT> flash monitor` |
| SafeStep: Build, Flash, Monitor | both in sequence |
| SafeStep: Dashboard | serves `dashboard/` on http://localhost:8765 |

`tools/serial_monitor.py <PORT> [--reset]` is an optional log viewer that does
not need ESP-IDF (`pip install pyserial`).

### Troubleshooting

- `idf.py: command not found`: the terminal has no ESP-IDF environment (step 1).
- Build errors after changing `sdkconfig.defaults` or the PSRAM mode:
  `idf.py fullclean`, delete `sdkconfig`, build again.
- Port busy or access denied: close any other serial monitor. On Linux, add
  yourself to the `dialout` group.

## MQTT interface

| Topic                | Direction        | Payload |
|----------------------|------------------|---------|
| `<prefix>/telemetry` | device → server  | `{"bpm":..,"temp":..,"acc":..,"status":".."}` every 5 s |
| `<prefix>/cmd`       | server → device  | `GET_HISTORY`, `CONFIG:{"bpm_max":120}` (40–220), `INFER:<label>` |
| `<prefix>/history`   | device → server  | last ~900 bytes of `history.csv` |
| `<prefix>/image`     | server → device  | JPEG as base64 (a `data:image/jpeg;base64,` prefix is accepted), max 64 KB |
| `<prefix>/result`    | device → server  | `{"boxes":[{"l":"fire","x":..,"y":..,"w":..,"h":..}],"safe":false,"state":"danger","ms":51}` (`state` is `safe` or `danger`) |

## Fire detection

Photos are decoded with `espressif/esp_new_jpeg`, reduced to about 320 px, then
scanned for bright red/orange/yellow areas (`main/vision.c`). Analysis takes
40–170 ms. It is a colour heuristic, not AI: strong orange light (sunset, lamps)
can trigger it, and a fire that is not visible as flames will not.

## Dashboard

`dashboard/index.html` is a single static page that talks to the device through
the same MQTT broker over WebSockets (`wss://broker.hivemq.com:8884/mqtt` by
default). It shows live telemetry with trends and the alarm state, loads the
flash history, sets `bpm_max`, and sends a photo (file or webcam) for fire
detection with the result drawn on the image.

Open it from a local web server (the webcam needs `http://localhost` or HTTPS):

```sh
python -m http.server 8765 --directory dashboard
```

then browse to http://localhost:8765. Broker URL and topic prefix can be
changed in the header; they are saved in the browser.
