from __future__ import annotations

import csv
from datetime import datetime, timezone
from pathlib import Path


class CsvRunLogger:
    FIELDNAMES = [
        "wall_time_iso",
        "monotonic_s",
        "command",
        "target_rpm",
        "commanded_rpm",
        "measured_rpm",
        "duty",
        "encoder_count",
        "controller_error",
        "imu_healthy",
        "imu_status",
        "quaternion_i",
        "quaternion_j",
        "quaternion_k",
        "quaternion_real",
        "gyro_x",
        "gyro_y",
        "gyro_z",
    ]

    def __init__(self, log_dir: Path, prefix: str = "spin") -> None:
        log_dir.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.path = log_dir / f"{prefix}_{timestamp}.csv"
        self._handle = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._handle, fieldnames=self.FIELDNAMES)
        self._writer.writeheader()

    def write(self, row: dict[str, object]) -> None:
        self._writer.writerow(row)
        self._handle.flush()

    def close(self) -> None:
        self._handle.close()
