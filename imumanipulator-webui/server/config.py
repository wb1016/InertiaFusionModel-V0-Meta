"""Configuration loading/saving for imumanipulator-webui."""

from __future__ import annotations

import json
from copy import deepcopy
from pathlib import Path
from typing import Any

#: Project root (parent of the `server/` package).
ROOT = Path(__file__).resolve().parent.parent

DEFAULTS: dict[str, Any] = {
    # Kinematics — confirmed: 1.8°/step motor, 16× microstepping (PCB-fixed),
    # no gearing: 200 × 16 / 360 = 8.8889 steps per degree.
    "steps_per_degree": 8.8889,
    # Mechanical travel limit per axis (6 directions: ±X, ±Y, ±Z).
    "limit_deg": 90,
    "server": {"host": "0.0.0.0", "port": 8080},
    "jobs_dir": "jobs",
    # Executor send window.  The firmware has a 64-byte hardware RX buffer and
    # no flow control, so we pace sends with `inter_command_delay_s` so the
    # firmware drains each command into its 32-slot queue before the next
    # arrives.  Keeping several commands queued ahead lets the firmware chain
    # consecutive G4 segments with no stop between them.
    "window": 8,
    "inter_command_delay_s": 0.01,
    "disable_on_complete": True,
    "serial": {
        "baud": 115200,
        "handshake_attempt_interval_s": 0.3,
        "handshake_timeout_s": 2.0,
    },
    "imu": {
        "port": 8888,
        # Candidate hosts for auto-connect (validated by hello handshake).
        "hosts": [],
        "mdns_name": "imumanipulator-imu.local",
        "rate_hz": 300,
        "hello_timeout_s": 5.0,
    },
    "watchdog": {"factor": 1.5, "margin_s": 3.0},
    "generator": {
        "max_speed_dps": 45.0,
        "max_accel_dpss": 22.0,
        "max_disp_deg": 60.0,
        "duration_s": 60.0,
        "seg_rate_hz": 10.0,
        "seed": 6767,
    },
}


class Config:
    """JSON-backed config with defaults merged underneath."""

    def __init__(self, path: Path | str | None = None):
        self.path = Path(path) if path is not None else ROOT / "config.json"
        self.data = deepcopy(DEFAULTS)
        if self.path.exists():
            with open(self.path, "r", encoding="utf-8") as f:
                loaded = json.load(f)
            self._merge(self.data, loaded)

    @staticmethod
    def _merge(base: dict[str, Any], override: dict[str, Any]) -> None:
        for key, value in override.items():
            if isinstance(value, dict) and isinstance(base.get(key), dict):
                Config._merge(base[key], value)
            else:
                base[key] = value

    def save(self) -> None:
        with open(self.path, "w", encoding="utf-8") as f:
            json.dump(self.data, f, indent=2)

    @property
    def steps_per_degree(self) -> float:
        return float(self.data["steps_per_degree"])

    @property
    def limit_steps(self) -> int:
        return round(self.data["limit_deg"] * self.steps_per_degree)

    @property
    def jobs_dir(self) -> Path:
        p = Path(self.data["jobs_dir"])
        if not p.is_absolute():
            p = ROOT / p
        return p
