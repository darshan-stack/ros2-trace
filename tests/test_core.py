import json
from pathlib import Path

import pytest

from ros2_trace.core import (
    TraceError,
    build_record_command,
    compare_runs,
    load_manifest,
    read_topics_file,
    resolve_bag_path,
)


def test_build_record_command_explicit_topics(tmp_path: Path) -> None:
    command = build_record_command(
        tmp_path / "bag",
        ["/camera/image", "/tf", "/camera/image"],
        all_topics=False,
        use_sim_time=True,
    )
    assert command == [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--output",
        str(tmp_path / "bag"),
        "--topics",
        "/camera/image",
        "/tf",
        "--use-sim-time",
    ]


def test_record_command_requires_exactly_one_topic_mode(tmp_path: Path) -> None:
    with pytest.raises(TraceError, match="exactly one"):
        build_record_command(tmp_path / "bag", [], all_topics=False)
    with pytest.raises(TraceError, match="exactly one"):
        build_record_command(tmp_path / "bag", ["/tf"], all_topics=True)


def test_record_command_rejects_option_injection(tmp_path: Path) -> None:
    with pytest.raises(TraceError, match="Invalid topic"):
        build_record_command(tmp_path / "bag", ["--all"], all_topics=False)


def test_read_topics_file_ignores_comments_and_deduplicates(tmp_path: Path) -> None:
    topics_file = tmp_path / "topics.txt"
    topics_file.write_text("# comment\n/tf  # transform\n/tf\n/camera/image\n", encoding="utf-8")
    assert read_topics_file(topics_file) == ["/tf", "/camera/image"]


def test_resolve_run_manifest_guards_bag_path_escape(tmp_path: Path) -> None:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    manifest = {
        "schema_version": 1,
        "run_id": "run",
        "status": "complete",
        "started_at": "now",
        "recording": {"topics": []},
        "bag_path": "../outside",
    }
    (run_dir / "run.json").write_text(json.dumps(manifest), encoding="utf-8")
    with pytest.raises(TraceError, match="outside"):
        resolve_bag_path(run_dir)


def _write_manifest(run_dir: Path, run_id: str, topics: list[str], size: int) -> None:
    run_dir.mkdir()
    (run_dir / "bag").mkdir()
    payload = {
        "schema_version": 1,
        "run_id": run_id,
        "status": "complete",
        "started_at": "2026-12-11T00:00:00Z",
        "finished_at": "2026-12-11T00:00:10Z",
        "recording": {"topics": topics, "use_sim_time": False},
        "storage_id": "mcap",
        "bag_path": "bag",
        "artifacts": [{"path": "bag/data.mcap", "size_bytes": size, "kind": "mcap"}],
    }
    (run_dir / "run.json").write_text(json.dumps(payload), encoding="utf-8")


def test_compare_runs_reports_capture_metadata_and_sizes(tmp_path: Path) -> None:
    left, right = tmp_path / "baseline", tmp_path / "candidate"
    _write_manifest(left, "baseline", ["/tf", "/odom"], 100)
    _write_manifest(right, "candidate", ["/tf", "/camera"], 150)
    result = compare_runs(left, right)
    assert result["same_topics"] is False
    assert result["left_only_topics"] == ["/odom"]
    assert result["right_only_topics"] == ["/camera"]
    assert result["artifact_size_delta_bytes_right_minus_left"] == 50


def test_load_manifest_rejects_unknown_schema(tmp_path: Path) -> None:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    (run_dir / "run.json").write_text('{"schema_version":99}', encoding="utf-8")
    with pytest.raises(TraceError, match="schema"):
        load_manifest(run_dir)
