# Ball and Plate Control System — GUI

The PyQt6 desktop application provides live camera and controller views, target and PID configuration, servo calibration, telemetry plots, and CSV recording.

## Technology

- Python 3
- PyQt6
- PyQtGraph
- NumPy and OpenCV
- UDP for camera frames, telemetry, and JSON controller commands

## Setup

Run these commands from the repository root:

```powershell
cd gui
python -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
$env:PYTHONPATH = "src"
python -m main
```

Connect to the `BallPlateSystem` Wi-Fi access point before using live hardware features.

## Network Ports

| Service | Port | Transport |
| ------- | ---- | --------- |
| Camera frames | 9000 camera / 9001 PC | UDP |
| Controller JSON commands | 9002 | UDP |
| Controller telemetry | 9003 | UDP broadcast |
| Vision tuning | 9006 | UDP |

The ESP32-CAM frames are 160 x 120 grayscale images split into UDP packets. The GUI periodically sends `HELO` registration packets and reassembles complete frame sequences.

## Source Layout

```text
gui/src/
├── communication/
│   ├── camera_receiver.py   # Frame packet reassembly
│   ├── esp_sender.py         # JSON commands to the ESP32-S3
│   └── telemetry_receiver.py # Validated telemetry parsing
├── widgets/
│   ├── camera_calibration.py # Camera preview and tuning
│   ├── controller_panel.py  # Targets, gains, and control
│   ├── plots.py             # Position and error plots
│   └── telemetry.py         # Telemetry status and values
├── config.py                # Hosts, ports, and plate constants
├── live_telemetry.py        # Standalone telemetry viewer
├── main.py                  # Application entry point
├── main_window.py           # Dashboard window and runtime bridge
├── record_telemetry.py      # CSV recording implementation
└── state.py                 # Shared GUI state
```

## Main Features

- **Dashboard:** live controller status, position/error plots, and camera-calibration navigation.
- **Target control:** sends X/Y setpoints from -110 to 110 mm.
- **PID tuning:** configures independent X/Y Kp, Ki, and Kd values.
- **Servo calibration:** updates neutral pulse widths from 1000 to 2000 us.
- **Control commands:** start, stop, and reset the controller.
- **Telemetry modes:** position, velocity, and servo data are available from the firmware.
- **Recording:** saves position-mode samples to a user-selected CSV file.

## Standalone Telemetry Viewer

```powershell
$env:PYTHONPATH = "src"
python -m live_telemetry
```

Options:

```text
--port PORT                 UDP receive port (default: 9003)
--stale-timeout SECONDS     Time before a live link is marked stale
```

The viewer only listens; it does not send commands to the controller.

## Tests

```powershell
python -m unittest discover -s tests -v
```

The tests cover telemetry parsing and receiver behavior and do not require physical hardware.

## Troubleshooting

- **Port 9003 is unavailable:** stop another GUI or telemetry viewer already using the port.
- **No camera frames:** verify Wi-Fi connectivity, camera IP, firewall permissions, and `HELO` registration.
- **No telemetry:** confirm the PC is on `BallPlateSystem`, UDP 9003 is permitted, and the S3 telemetry task is initialized.
- **Stale telemetry:** the S3 is not receiving or broadcasting fresh data. It does not publish samples when the camera measurement is invalid or stale.
