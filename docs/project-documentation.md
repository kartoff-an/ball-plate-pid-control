# Ball-and-Plate PID Control Project

This document summarizes the system, hardware, software workflow, experimental
operation, and representative views of the 2-DOF ball-and-plate platform.

## System Overview

The platform uses a digital camera to measure the ball position and two servo
motors to tilt a plate in the X and Y directions. The ESP32-S3 compares the
measured position with a target position, calculates separate PID outputs for
the two axes, and commands the servo actuator through a PCA9685 driver.

The default target is the plate center:

- Target coordinate: `(x_d, y_d) = (0, 0) mm`
- Plate coordinate range: `-110` to `110 mm` on both axes
- Control period: `10 ms`
- Actuator correction limit: approximately `±80 us`

An external disturbance, such as a push or tap on the ball, is rejected by the
closed-loop controller.

![Control loop](images/01-control-loop.png)

### Signal Flow

1. The ESP32-CAM captures a 160 × 120 grayscale frame.
2. Threshold-based blob detection finds the largest bright ball-like region.
3. The detected pixel coordinates are sent to the ESP32-S3 over ESP-NOW.
4. The S3 converts the coordinates to millimeters using
   `220 mm / 120 px = 1.83 mm per px`.
5. Two independent PID controllers calculate correction values:
   `u(k) = Kp e(k) + Ki Σe(k)dt + Kd de(k)/dt`.
6. PCA9685 servo pulses tilt the plate and reject the disturbance.
7. Position telemetry is broadcast over Wi-Fi to the GUI for monitoring.

## Hardware and Wiring

The ESP32-CAM acts as the vision node, while the ESP32-S3 acts as the controller
and Wi-Fi access point. A regulated supply powers the servo circuit and the
PCA9685, and the ESP32 boards share a common ground.

![ESP32-CAM, ESP32-S3, PCA9685, and servo wiring](images/02-wiring-diagram.png)

### Main Hardware

| Component | Function |
| --- | --- |
| ESP32-CAM | Captures and streams grayscale frames |
| ESP32-S3 | Receives measurements, runs PID control, and sends servo commands |
| PCA9685 | Generates 50 Hz PWM servo pulses |
| Servo X — channel 1 | Controls the X-axis plate tilt |
| Servo Y — channel 0 | Controls the Y-axis plate tilt |
| External 5 V supply | Supplies servo and PCA9685 power |

The ESP32-S3 initially uses neutral pulses of `1450 us` for X and `1500 us`
for Y. Pulse values are software-limited to `1000–2000 us`.

## Camera Calibration

The GUI calibration page displays the live grayscale camera feed and a binary
threshold preview. Runtime detector parameters include the threshold, minimum
and maximum ball area, fill and aspect limits, minimum fill ratio, maximum
tracking jump, and smoothing alpha.

The green outline marks the candidate region and the circle marks the detected
ball center. Calibration should produce one stable ball region and reject
unrelated bright objects in the frame.

![Vision calibration interface](images/03-vision-calibration.png)

### Calibration procedure

1. Open **Calibrate Vision** from the desktop GUI.
2. Place the ball in the center of the plate.
3. Adjust the threshold until the ball is isolated in the binary preview.
4. Check the minimum and maximum area limits against the real ball size.
5. Apply the settings and verify that only the ball remains detected.
6. Stop calibration and return to the main dashboard.

## Desktop GUI

The GUI is a PyQt6 application running on the ESP32-S3 Wi-Fi network. It
provides target and PID controls, servo-neutral calibration, live telemetry,
camera calibration, plots, and CSV recording.

### Network communication

| Link | Port | Protocol |
| --- | ---: | --- |
| ESP32-CAM frame stream | 9000 camera / 9001 PC | UDP |
| ESP32-S3 command messages | 9002 | UDP JSON |
| ESP32-S3 telemetry | 9003 | UDP broadcast |
| Vision tuning | 9006 | UDP |


## Experimental Response

The following coefficients were used for the final validation and response
test:

| Gain | X axis | Y axis |
| --- | ---: | ---: |
| Kp | 1.400 | 1.400 |
| Ki | 0.300 | 0.300 |
| Kd | 0.300 | 0.300 |

These gains were applied to both independent PID controllers before final
operation and disturbance testing.

The following response plot shows ball X/Y position as the controller recovers
from an initial disturbance. The dashed lines represent the target position
in millimeters.

![Ball position versus time](images/04-position-response.png)

The curves demonstrate:

- large initial displacement in both axes;
- underdamped oscillation before convergence;
- decreasing overshoot as the PID loop settles;
- successful convergence near the zero-millimeter setpoint.

Tuning or disturbance size will change rise time, overshoot, settling time,
and steady-state error.

## Physical Construction

The plate is mounted on two 2-DOF linkages driven by the servos. The camera is
positioned above the plate and is connected to the ESP32-CAM module. The
electronic controls and PCA9685 are mounted below the platform.

![Complete project and connected laptop](images/05-project-overview.png)

The wooden base, plate assembly, ball, camera mast, and electronics are arranged
as one compact test platform.

![Ball-and-plate operation with GUI](images/06-project-operation.png)

## Project Views

### Front View

![Front view of the project](images/07-front-view.png)

### Side and Rear Views

![Side and rear views of the project](images/08-side-rear-views.png)