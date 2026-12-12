# Ball and Plate PID Control

A 2-DOF ball-and-plate balancing platform developed for a Feedback and Control Systems project. An ESP32-CAM detects the ball, an ESP32-S3 runs the control loop, and a PyQt6 desktop application provides camera calibration, monitoring, configuration, and telemetry recording.

## System Architecture

- **Vision node:** ESP32-CAM, ESP-IDF, grayscale capture, bright-region ball detection, ESP-NOW measurement messages, and UDP frame streaming.
- **Controller node:** ESP32-S3, ESP-IDF, Wi-Fi access point, ESP-NOW measurement receiver, dual-axis PID task, and PCA9685 servo output.
- **Desktop GUI:** Python, PyQt6, PyQtGraph, and OpenCV-compatible calibration tools.
- **Actuation:** Two servo motors, with PCA9685 channels 1 and 0 used for the X and Y axes.

## Repository Map

```text
ball-plate-pid-control/
├── firmware/
│   ├── esp32_cam/  # Ball detection and camera streaming
│   └── esp32_s3/   # Wi-Fi AP, control loop, and servo commands
├── gui/             # PyQt6 desktop application
├── tools/
│   └── calibration/ # Standalone PID and servo calibration utilities
├── docs/
│   └── development/ # Development notes and checklists
├── CAD/             # 3MF and STL mechanical parts
└── README.md
```

## Communication

The ESP32-CAM registers with the ESP32-S3 network and sends packed ball measurements over ESP-NOW. The S3 converts 160 x 120 camera coordinates to ±110 mm plate coordinates, runs the PID loop at 10 ms intervals, and broadcasts UDP telemetry on port 9003.

The GUI:

- listens for S3 telemetry at UDP port 9003;
- receives camera frames at UDP port 9001 after registering with the camera;
- sends JSON target, PID gain, servo-neutral, control, and telemetry-mode commands to the S3 on UDP port 9002;
- provides live plots and optional CSV position telemetry recording.

See [project documentation](docs/project-documentation.md) for the control
diagram, hardware wiring, GUI calibration, response plots, and project views.

## Quick Start

```powershell
cd gui
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
$env:PYTHONPATH = "src"
python -m main
```

Connect the PC to the `BallPlateSystem` Wi-Fi access point before starting the GUI. Build and flash the two ESP-IDF projects with their corresponding README instructions.