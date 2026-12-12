import json
from pathlib import Path

import pytest

from ros2_trace.config import load_run_config
from ros2_trace.core import TraceError


def _write_config(path: Path, payload: dict) -> Path:
    path.write_text(json.dumps(payload), encoding="utf-8")
    return path


def test_load_run_config_normalizes_topics_and_resolves_files_relative_to_config(
    tmp_path: Path,
) -> None:
    qos = tmp_path / "qos.yaml"
    qos.write_text("/camera: {}\n", encoding="utf-8")
    config_path = _write_config(
        tmp_path / "run.json",
        {
            "schema_version": 1,
            "topics": [" /camera ", "/tf", "/camera"],
            "use_sim_time": True,
            "duration_seconds": 5,
            "qos_overrides_file": "qos.yaml",
            "labels": ["nightly", "nightly"],
            "robot_id": "robot-7",
            "experiment_id": "grasp-42",
            "source_revision": "a1b2c3d",
            "metadata": {"trial": 3, "note": "validation"},
        },
    )

    loaded = load_run_config(config_path)

    assert loaded["topics"] == ["/camera", "/tf"]
    assert loaded["use_sim_time"] is True
    assert loaded["duration_seconds"] == 5
    assert loaded["qos_overrides_file"] == str(qos.resolve())
    assert loaded["labels"] == ["nightly"]
    assert loaded["robot_id"] == "robot-7"
    assert loaded["experiment_id"] == "grasp-42"
    assert loaded["metadata"] == {"trial": 3, "note": "validation"}


def test_load_run_config_all_topics_mode(tmp_path: Path) -> None:
    config_path = _write_config(
        tmp_path / "run.json", {"schema_version": 1, "all_topics": True}
    )
    config = load_run_config(config_path)
    assert config["all_topics"] is True
    assert config["topics"] == []


@pytest.mark.parametrize(
    "payload",
    [
        {"schema_version": 2, "topics": ["/tf"]},
        {"schema_version": 1},
        {"schema_version": 1, "topics": ["/tf"], "all_topics": True},
        {"schema_version": 1, "topics": [], "all_topics": False},
        {"schema_version": 1, "topics": ["/tf"], "extra": "not allowed"},
        {"schema_version": 1, "topics": ["/tf"], "use_sim_time": "yes"},
        {"schema_version": 1, "topics": ["/tf"], "duration_seconds": float("inf")},
        {"schema_version": 1, "topics": ["/tf"], "metadata": {"nested": []}},
    ],
)
def test_load_run_config_rejects_invalid_settings(tmp_path: Path, payload: dict) -> None:
    with pytest.raises(TraceError):
        load_run_config(_write_config(tmp_path / "run.json", payload))


def test_load_run_config_rejects_missing_referenced_file(tmp_path: Path) -> None:
    config_path = _write_config(
        tmp_path / "run.json",
        {"schema_version": 1, "topics": ["/tf"], "storage_config_file": "missing.yaml"},
    )
    with pytest.raises(TraceError, match="does not exist"):
        load_run_config(config_path)


def test_load_run_config_rejects_malformed_json(tmp_path: Path) -> None:
    config_path = tmp_path / "run.json"
    config_path.write_text("{broken", encoding="utf-8")
    with pytest.raises(TraceError, match="Cannot read run config"):
        load_run_config(config_path)


def test_load_run_config_reports_invalid_referenced_path(tmp_path: Path) -> None:
    config_path = _write_config(
        tmp_path / "run.json",
        {"schema_version": 1, "topics": ["/tf"], "qos_overrides_file": "bad\u0000path"},
    )
    with pytest.raises(TraceError, match="Invalid path"):
        load_run_config(config_path)
