# GUI Implementation Status

**Project:** 2-DOF Ball and Plate Balancing Platform
**Framework:** PyQt6

## Implemented

- [x] Main window, maximized startup, and dashboard layout.
- [x] Live camera-frame reception and camera-calibration page.
- [x] Ball position, target position, error, and controller status displays.
- [x] Target X/Y setpoint controls in millimeters.
- [x] Independent X/Y PID gain controls.
- [x] Servo-neutral calibration controls.
- [x] Start, stop, and reset PID commands.
- [x] UDP telemetry receiver and stale-link detection.
- [x] Position, velocity, and servo telemetry parsing.
- [x] Live position and tracking-error plots.
- [x] User-selected CSV telemetry recording.
- [x] Standalone live telemetry viewer.
- [x] Automated telemetry receiver tests.

## Communication

- [x] UDP JSON commands from the GUI to the ESP32-S3.
- [x] UDP telemetry reception from the ESP32-S3.
- [x] UDP frame reception and reassembly from the ESP32-CAM.
- [x] Camera registration with repeated `HELO` packets.
- [x] Thread-safe Qt signal bridge for receiver callbacks.

## Remaining Work

- [ ] Improve layout behavior for smaller window sizes.
- [ ] Add acknowledgement display for all controller command responses.
- [ ] Add persistent GUI state for PID gains and servo neutrals.
- [ ] Expand tests for camera frame reassembly and calibration interactions.
- [ ] Remove or formally handle any unresolved firmware merge conflicts before hardware validation.
