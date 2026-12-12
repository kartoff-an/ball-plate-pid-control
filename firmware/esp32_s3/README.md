# ESP32-S3 Controller Firmware

This ESP-IDF project is the controller side of the ball-and-plate system. It
contains modules for creating a Wi-Fi access point, receiving ball measurements
from the ESP32-CAM over ESP-NOW, driving a PCA9685 PWM controller, and running
two-axis PID control.

## Hardware

- ESP32-S3 development board.
- PCA9685 PWM driver connected to I2C at address `0x40`.
- Servos connected to PCA9685 channels 0 and 1 for the two plate axes.
- ESP32-CAM running the companion firmware in `../esp32_cam`.

Use a suitable external supply for the servos and connect its ground to the
controller/PCA9685 ground. Do not assume the ESP32-S3 board can supply servo
power.

## Configure the connection

The access point configuration is in `main/wifi_ap.c`. Its SSID and password
must match the station credentials in
`../esp32_cam/main/wifi_station.c`. The current AP channel is 1; the camera and
controller must use a compatible channel for ESP-NOW.

The ESP32-CAM sends measurements to the S3 using the packed
`ball_measurement_t` payload defined in `main/include/ball_measurement.h` and
the camera project's matching header. Keep the two definitions and protocol
version in sync if the payload changes.

## Build, flash, and monitor

Open an ESP-IDF-enabled terminal at the repository root, then run:

```sh
cd firmware/esp32_s3
idf.py set-target esp32s3
idf.py build
idf.py -p PORT flash monitor
```

## Source layout

- `main/app_main.c` — Application startup and module initialization.
- `main/wifi_ap.c` — Wi-Fi access-point setup.
- `main/ball_receiver.c` — ESP-NOW measurement receiver and latest-measurement
  storage.
- `main/pid_controller.c` — 10 ms dual-axis PID task, setpoint ramping, servo correction, and telemetry publication.
- `main/pca9685.c` — I2C initialization and PCA9685 pulse generation.
- `main/config_commands.c` — UDP JSON target, PID, servo, control, and telemetry-mode commands.
- `main/telemetry.c` — 20 Hz UDP telemetry broadcast service.
- `main/include/` — Public module headers and the shared measurement payload.

## Runtime behavior

The S3 creates the `BallPlateSystem` access point, initializes the PCA9685 at I2C address `0x40`, receives camera measurements through ESP-NOW, and starts the PID control and UDP command tasks.

The controller samples fresh detected measurements, converts pixels to plate coordinates, and applies independent PID calculations. Servo output is clamped to 1000–2000 us and limited by slew and correction limits. Invalid or stale measurements clear PID state and return both servos to their neutral pulses.