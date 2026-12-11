import json
from pathlib import Path
from typing import Any

from jsonschema import Draft202012Validator
from jsonschema.validators import validator_for

SCHEMA_DIR = Path(__file__).resolve().parents[1] / "schemas"


def _load_schema(name: str) -> dict[str, Any]:
    return json.loads((SCHEMA_DIR / name).read_text(encoding="utf-8"))


def _validate(schema_name: str, instance: dict[str, Any]) -> None:
    schema = _load_schema(schema_name)
    validator_for(schema).check_schema(schema)
    Draft202012Validator(schema, format_checker=Draft202012Validator.FORMAT_CHECKER).validate(
        instance
    )


def test_run_manifest_schema_accepts_telemetry_and_event_artifacts() -> None:
    _validate(
        "run-v1.schema.json",
        {
            "schema_version": 1,
            "run_id": "run-001",
            "status": "complete",
            "started_at": "2026-12-11T00:00:00Z",
            "finished_at": "2026-12-11T00:00:05Z",
            "elapsed_seconds": 5,
            "stop_reason": "duration_reached",
            "return_code": 0,
            "storage_id": "mcap",
            "bag_path": "bag",
            "host_context": {
                "os": "Linux",
                "os_release": "6.x",
                "machine": "x86_64",
                "python": "3.12.3",
                "ros_distro": "jazzy",
                "rmw_implementation": None,
                "ros_domain_id": None,
            },
            "host_telemetry": {
                "enabled": True,
                "path": "host-telemetry.jsonl",
                "interval_seconds": 1,
                "time_source": "host_wall_clock_utc",
            },
            "host_telemetry_result": {
                "path": "host-telemetry.jsonl",
                "interval_seconds": 1,
                "sample_count": 5,
                "write_error_count": 0,
                "time_source": "host_wall_clock_utc",
            },
            "inference_events_path": "inference-events.jsonl",
            "recording": {
                "topics": ["/camera/image"],
                "all_topics": False,
                "use_sim_time": False,
                "requested_duration_seconds": 5,
                "qos_overrides_file": None,
                "storage_config_file": None,
            },
            "command": ["ros2", "bag", "record"],
            "artifacts": [
                {"path": "bag/data.mcap", "size_bytes": 10, "kind": "mcap"},
                {
                    "path": "host-telemetry.jsonl",
                    "size_bytes": 100,
                    "kind": "host_telemetry",
                },
                {
                    "path": "inference-events.jsonl",
                    "size_bytes": 50,
                    "kind": "inference_events",
                },
            ],
        },
    )


def test_host_telemetry_schema_accepts_missing_readings() -> None:
    _validate(
        "host-telemetry-v1.schema.json",
        {
            "schema_version": 1,
            "sample_time_unix_ns": 100,
            "sample_time_utc": "2026-12-11T00:00:00Z",
            "monotonic_ns": 50,
            "cpu_percent": None,
            "memory_total_bytes": None,
            "memory_available_bytes": None,
            "memory_used_bytes": None,
            "disk_free_bytes": None,
            "temperatures": [],
        },
    )


def test_inference_event_schema_accepts_optional_input_timestamp() -> None:
    _validate(
        "inference-event-v1.schema.json",
        {
            "schema_version": 1,
            "event_type": "inference",
            "event_time_unix_ns": 100,
            "event_time_utc": "2026-12-11T00:00:00Z",
            "monotonic_ns": 50,
            "model_id": "detector-v1",
            "latency_ms": 8.5,
            "status": "success",
            "input_timestamp_ns": None,
        },
    )
