import json
from pathlib import Path

from ros2_trace.core import validate_run


def _create_run(tmp_path: Path) -> Path:
    run_dir = tmp_path / "run"
    bag_dir = run_dir / "bag"
    bag_dir.mkdir(parents=True)
    (bag_dir / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n", encoding="utf-8")
    (bag_dir / "segment.mcap").write_bytes(b"test-mcap-segment")
    artifacts = []
    for relative_path, kind in (
        ("bag/metadata.yaml", "rosbag2_metadata"),
        ("bag/segment.mcap", "mcap"),
    ):
        artifacts.append(
            {
                "path": relative_path,
                "size_bytes": (run_dir / relative_path).stat().st_size,
                "kind": kind,
            }
        )
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "run_id": "run",
                "status": "complete",
                "started_at": "2026-12-11T00:00:00Z",
                "recording": {"topics": ["/tf"]},
                "bag_path": "bag",
                "artifacts": artifacts,
            }
        ),
        encoding="utf-8",
    )
    return run_dir


def test_validate_run_checks_artifact_sizes_and_optional_hashes(tmp_path: Path) -> None:
    run_dir = _create_run(tmp_path)

    result = validate_run(run_dir, sha256=True)

    assert result["valid"] is True
    assert result["checked_artifact_count"] == 2
    assert result["checksum_algorithm"] == "sha256"
    assert len(result["sha256"]["bag/segment.mcap"]) == 64
    assert result["errors"] == []


def test_validate_run_reports_artifact_size_drift(tmp_path: Path) -> None:
    run_dir = _create_run(tmp_path)
    segment = run_dir / "bag" / "segment.mcap"
    segment.write_bytes(segment.read_bytes() + b"changed")

    result = validate_run(run_dir)

    assert result["valid"] is False
    assert any("artifact size changed" in error for error in result["errors"])


def test_validate_run_rejects_artifact_path_escape(tmp_path: Path) -> None:
    run_dir = _create_run(tmp_path)
    manifest_path = run_dir / "run.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["artifacts"].append(
        {"path": "../../outside.mcap", "size_bytes": 0, "kind": "mcap"}
    )
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    result = validate_run(run_dir)

    assert result["valid"] is False
    assert any("not a safe relative path" in error for error in result["errors"])


def test_validate_run_rejects_incomplete_capture(tmp_path: Path) -> None:
    run_dir = _create_run(tmp_path)
    manifest_path = run_dir / "run.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    manifest["status"] = "failed"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    result = validate_run(run_dir)

    assert result["valid"] is False
    assert "run status is 'failed', not 'complete'" in result["errors"]
