import json
from pathlib import Path

import pytest

from ros2_trace import telemetry
from ros2_trace.telemetry import HostTelemetryRecorder, host_context


def test_host_telemetry_writes_timestamped_jsonl_sample(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(telemetry, "_read_cpu_counters", lambda: (100, 40))
    monkeypatch.setattr(
        telemetry,
        "_read_memory",
        lambda: {
            "memory_total_bytes": 1000,
            "memory_available_bytes": 400,
            "memory_used_bytes": 600,
        },
    )
    monkeypatch.setattr(
        telemetry, "_read_temperatures", lambda: [{"sensor": "cpu", "celsius": 45.0}]
    )

    recorder = HostTelemetryRecorder(tmp_path, interval_seconds=3600)
    recorder.start()
    summary = recorder.stop()

    rows = [
        json.loads(line)
        for line in (tmp_path / "host-telemetry.jsonl").read_text().splitlines()
    ]
    assert len(rows) == 1
    assert rows[0]["schema_version"] == 1
    assert rows[0]["sample_time_unix_ns"] > 0
    assert rows[0]["sample_time_utc"].endswith("Z")
    assert rows[0]["cpu_percent"] is None
    assert rows[0]["memory_used_bytes"] == 600
    assert rows[0]["temperatures"] == [{"sensor": "cpu", "celsius": 45.0}]
    assert summary["sample_count"] == 1
    assert summary["time_source"] == "host_wall_clock_utc"


def test_host_telemetry_rejects_out_of_range_interval(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="between 0.1 and 3600"):
        HostTelemetryRecorder(tmp_path, interval_seconds=0.01)


def test_host_context_reports_runtime_without_hostname() -> None:
    context = host_context()
    assert context["os"]
    assert context["python"]
    assert "hostname" not in context
