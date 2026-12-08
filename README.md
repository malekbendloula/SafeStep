# SafeStep

SafeStep is an ESP32-S3 smart assistance device with environmental sensing,
fall/SOS controls, flash history logging, MQTT telemetry, an LCD status display,
and JPEG image analysis using a YOLO model.

## Requirements

- ESP-IDF 6.0 or newer
- ESP32-S3 board with 8 MB PSRAM
- ESP-IDF component dependencies declared in `main/idf_component.yml`

## Configuration

Run `idf.py menuconfig` and set the Wi-Fi and MQTT values under
**SafeStep Configuration**:

- Wi-Fi SSID
- Wi-Fi password
- MQTT broker URI

Build and flash:

```sh
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```
