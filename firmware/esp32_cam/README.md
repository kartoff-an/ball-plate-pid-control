# ESP32-CAM Vision Firmware

This ESP-IDF project powers the vision sensor for the ball-and-plate control
system. The ESP32-CAM captures grayscale camera frames, identifies the ball by
its bright connected region, reports the result to the ESP32-S3 controller over
ESP-NOW, and streams live frames to a desktop client over UDP.

## Overview

- Captures 160 × 120 grayscale frames using the ESP32-CAM pinout.
- Tracks the largest bright connected component while enforcing configured
  area/size limits.
- Sends ball measurements (frame sequence, detection flag, center point, and
  area) to the controller board over ESP-NOW.
- Streams raw grayscale frames to a registered UDP client on port `9000`.
- Works as the companion sensor node for the firmware in `../esp32_s3`.

## Hardware and requirements

- ESP32-CAM (or equivalent board with the same camera pinout and
  PSRAM support).
- ESP-IDF installed and configured in the terminal environment.
- ESP32-S3 controller running the companion firmware in `../esp32_s3`.
- A stable Wi-Fi link between the camera and the S3 access point.

The project defaults target the `esp32` chip, enable PSRAM, and use a 4 MB
flash configuration in `sdkconfig.defaults`.

## System flow

1. The camera connects to the Wi-Fi access point created by the ESP32-S3.
2. The ESP-NOW peer is configured with the controller MAC address.
3. The camera starts its image-processing loop and detects the ball in each
   frame.
4. A ball measurement packet is transmitted to the S3 for the control loop.
5. A UDP client can register by sending `HELO` to the camera's IP and port
   `9000`, after which the camera streams `GRAY`-prefixed frame data.

## Source layout

- `main/app_main.c` — startup sequence and module initialization.
- `main/camera.c` — camera setup, capture loop, and frame processing.
- `main/ball_detection.c` — ball detection and connected-component logic.
- `main/ball_now.c` — ESP-NOW send/receive logic for controller communication.
- `main/wifi_station.c` — Wi-Fi station connection to the S3 network.
- `main/wifi_stream.c` — UDP stream server and frame transmission.
- `main/vision_tuner.c` — vision tuning / calibration helpers.
- `main/include/` — shared data structures and public headers.
- `sdkconfig.defaults` — default ESP-IDF configuration for this project.

## Connection configuration

The camera connects to the access point created by the ESP32-S3. Make sure the
SSID and password in `main/wifi_station.c` match the access point settings in
`../esp32_s3/main/wifi_ap.c`.

The ESP32-S3 MAC address is configured as `S3_AP_MAC` in `main/app_main.c`.
Update that value if the controller board has a different MAC address. Both
boards must share the same Wi-Fi channel for ESP-NOW to work reliably.

## Build, flash, and monitor

Open an ESP-IDF-enabled terminal at the repository root, then run:

```sh
cd firmware/esp32_cam
idf.py set-target esp32
idf.py build
idf.py -p PORT flash monitor
```