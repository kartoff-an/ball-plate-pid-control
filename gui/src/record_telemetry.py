"""CSV recorder for ESP32-S3 position telemetry."""

import csv
from pathlib import Path

CSV_FIELDS = (
    "time_s",
    "ball_x_mm",
    "ball_y_mm",
    "error_x_mm",
    "error_y_mm",
)


class TelemetryRecorder:
    """Record position telemetry samples received by the GUI."""

    def __init__(self):
        self._file = None
        self._writer = None
        self._start_time = None
        self.sample_count = 0
        self.output_path = None

    @property
    def is_recording(self):
        return self._file is not None and not self._file.closed

    def start(self, output_path):
        """Start recording telemetry to a CSV file."""

        if self.is_recording:
            raise RuntimeError("Telemetry recording is already active")

        path = Path(output_path)
        path.parent.mkdir(parents=True, exist_ok=True)

        self._file = path.open(
            "w",
            newline="",
            encoding="utf-8",
        )

        self._writer = csv.DictWriter(
            self._file,
            fieldnames=CSV_FIELDS,
        )

        self._writer.writeheader()
        self._file.flush()

        self._start_time = None
        self.sample_count = 0
        self.output_path = path

    def record(self, sample):
        """Record one validated position-mode telemetry sample."""

        if not self.is_recording:
            return

        if sample.mode != "position":
            return

        values = (
            sample.ball_x_mm,
            sample.ball_y_mm,
            sample.error_x_mm,
            sample.error_y_mm,
        )

        if any(value is None for value in values):
            return

        # received_at uses time.monotonic() from the existing receiver.
        if self._start_time is None:
            self._start_time = sample.received_at

        elapsed_time = sample.received_at - self._start_time

        self._writer.writerow({
            "time_s": elapsed_time,
            "ball_x_mm": sample.ball_x_mm,
            "ball_y_mm": sample.ball_y_mm,
            "error_x_mm": sample.error_x_mm,
            "error_y_mm": sample.error_y_mm,
        })

        # Flush each sample to preserve data if recording is interrupted.
        self._file.flush()
        self.sample_count += 1

    def stop(self):
        """Stop recording and close the CSV file."""

        if not self.is_recording:
            return self.sample_count

        self._file.flush()
        self._file.close()

        count = self.sample_count

        self._file = None
        self._writer = None
        self._start_time = None

        return count