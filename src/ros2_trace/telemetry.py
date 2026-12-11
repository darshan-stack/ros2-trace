"""Low-overhead, best-effort Linux host telemetry for a recording run."""

from __future__ import annotations

import json
import os
import platform
import shutil
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any


def host_context() -> dict[str, str | None]:
    """Return non-secret host/runtime provenance without recording a hostname."""
    return {
        "os": platform.system(),
        "os_release": platform.release(),
        "machine": platform.machine(),
        "python": platform.python_version(),
        "ros_distro": os.environ.get("ROS_DISTRO"),
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
    }


def _read_cpu_counters() -> tuple[int, int] | None:
    """Return aggregate Linux CPU time and idle time in proc-stat ticks."""
    try:
        with Path("/proc/stat").open(encoding="utf-8") as stream:
            fields = stream.readline().split()
        if not fields or fields[0] != "cpu":
            return None
        values = [int(value) for value in fields[1:]]
        if len(values) < 4:
            return None
        # Linux guest and guest_nice are already included in user and nice.
        total = sum(values[:8])
        idle = values[3] + (values[4] if len(values) > 4 else 0)
        return total, idle
    except (OSError, ValueError):
        return None


def _read_memory() -> dict[str, int | None]:
    values: dict[str, int] = {}
    try:
        for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
            key, _, remainder = line.partition(":")
            parts = remainder.split()
            if key in {"MemTotal", "MemAvailable"} and parts:
                values[key] = int(parts[0]) * 1024
    except (OSError, ValueError):
        pass
    total = values.get("MemTotal")
    available = values.get("MemAvailable")
    used = total - available if total is not None and available is not None else None
    return {
        "memory_total_bytes": total,
        "memory_available_bytes": available,
        "memory_used_bytes": used,
    }


def _read_temperatures() -> list[dict[str, str | float]]:
    readings: list[dict[str, str | float]] = []
    for temp_path in sorted(Path("/sys/class/thermal").glob("thermal_zone*/temp")):
        try:
            raw = float(temp_path.read_text(encoding="utf-8").strip())
            celsius = raw / 1000 if abs(raw) > 1000 else raw
            if not -50 <= celsius <= 200:
                continue
            type_path = temp_path.parent / "type"
            label = (
                type_path.read_text(encoding="utf-8").strip()
                if type_path.exists()
                else temp_path.parent.name
            )
            readings.append({"sensor": label, "celsius": round(celsius, 2)})
        except (OSError, ValueError):
            continue
    return readings


def _utc_from_ns(timestamp_ns: int) -> str:
    dt = datetime.fromtimestamp(timestamp_ns / 1_000_000_000, tz=timezone.utc)
    return dt.isoformat(timespec="milliseconds").replace("+00:00", "Z")


class HostTelemetryRecorder:
    """Sample host metrics to JSONL while a rosbag2 recording is active.

    Unavailable readings are null or an empty list. Values are best-effort host
    counters and should not be interpreted as per-process usage or calibrated
    thermal measurements.
    """

    def __init__(self, run_dir: Path, interval_seconds: float = 1.0) -> None:
        if not 0.1 <= interval_seconds <= 3600:
            raise ValueError("telemetry interval must be between 0.1 and 3600 seconds")
        self.path = run_dir / "host-telemetry.jsonl"
        self.interval_seconds = interval_seconds
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._stream = None
        self._previous_cpu: tuple[int, int] | None = None
        self.sample_count = 0
        self.error_count = 0

    def start(self) -> None:
        self._stream = self.path.open("a", encoding="utf-8")
        self._write_sample()
        self._thread = threading.Thread(target=self._run, name="ros2-trace-telemetry", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop_event.wait(self.interval_seconds):
            self._write_sample()

    def _write_sample(self) -> None:
        now_unix_ns = time.time_ns()
        cpu_now = _read_cpu_counters()
        cpu_percent: float | None = None
        if cpu_now is not None and self._previous_cpu is not None:
            total_delta = cpu_now[0] - self._previous_cpu[0]
            idle_delta = cpu_now[1] - self._previous_cpu[1]
            if total_delta > 0:
                cpu_percent = round(100 * (total_delta - idle_delta) / total_delta, 2)
                cpu_percent = min(100.0, max(0.0, cpu_percent))
        if cpu_now is not None:
            self._previous_cpu = cpu_now

        memory = _read_memory()
        try:
            disk_free: int | None = shutil.disk_usage(self.path.parent).free
        except OSError:
            disk_free = None

        sample: dict[str, Any] = {
            "schema_version": 1,
            "sample_time_unix_ns": now_unix_ns,
            "sample_time_utc": _utc_from_ns(now_unix_ns),
            "monotonic_ns": time.monotonic_ns(),
            "cpu_percent": cpu_percent,
            **memory,
            "disk_free_bytes": disk_free,
            "temperatures": _read_temperatures(),
        }
        try:
            assert self._stream is not None
            self._stream.write(json.dumps(sample, separators=(",", ":"), sort_keys=True) + "\n")
            self._stream.flush()
            self.sample_count += 1
        except OSError:
            self.error_count += 1
            self._stop_event.set()

    def stop(self) -> dict[str, Any]:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=self.interval_seconds + 5)
        if self._stream is not None:
            try:
                self._stream.flush()
                os.fsync(self._stream.fileno())
            except OSError:
                self.error_count += 1
            self._stream.close()
            self._stream = None
        return {
            "path": self.path.name,
            "interval_seconds": self.interval_seconds,
            "sample_count": self.sample_count,
            "write_error_count": self.error_count,
            "time_source": "host_wall_clock_utc",
        }
