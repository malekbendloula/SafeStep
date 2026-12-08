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

Build and flash:

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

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
