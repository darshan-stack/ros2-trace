import json
from pathlib import Path

import pytest

from ros2_trace import dashboard
from ros2_trace.core import TraceError


def make_run(root: Path, folder: str, run_id: str, topics: list[str]) -> Path:
    run = root / folder
    bag = run / "bag"
    bag.mkdir(parents=True)
    (bag / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n", encoding="utf-8")
    (bag / "segment.mcap").write_bytes(b"not-a-real-mcap")
    artifacts = []
    for relative, kind in (("bag/metadata.yaml", "rosbag2_metadata"), ("bag/segment.mcap", "mcap")):
        artifacts.append(
            {"path": relative, "kind": kind, "size_bytes": (run / relative).stat().st_size}
        )
    (run / "run.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "run_id": run_id,
                "status": "complete",
                "started_at": "2026-12-12T00:00:00Z",
                "finished_at": "2026-12-12T00:00:05Z",
                "elapsed_seconds": 5.0,
                "stop_reason": "duration_reached",
                "return_code": 0,
                "storage_id": "mcap",
                "bag_path": "bag",
                "recording": {"topics": topics, "all_topics": False, "use_sim_time": False},
                "host_context": {"ros_distro": "jazzy", "rmw_implementation": "rmw_fastrtps_cpp"},
                "artifacts": artifacts,
            }
        ),
        encoding="utf-8",
    )
    return run


def test_discovery_finds_direct_runs_and_sorts_newest_first(tmp_path: Path) -> None:
    older = make_run(tmp_path, "older", "older", ["/tf"])
    newer = make_run(tmp_path, "newer", "newer", ["/odom"])
    for run, started_at in (
        (older, "2026-12-11T00:00:00Z"),
        (newer, "2026-12-12T00:00:00Z"),
    ):
        manifest_path = run / "run.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["started_at"] = started_at
        manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    result = dashboard._discover_runs(tmp_path)
    assert [run["run_id"] for run in result] == ["newer", "older"]
    assert result[0]["key"] == "newer"


def test_discovery_accepts_run_folder_as_root(tmp_path: Path) -> None:
    run = make_run(tmp_path, "run", "run-one", ["/tf"])
    result = dashboard._discover_runs(run)
    assert len(result) == 1
    assert result[0]["key"] == "."


def test_safe_run_path_rejects_escape_and_symlink(tmp_path: Path) -> None:
    root = tmp_path / "runs"
    root.mkdir()
    external = make_run(tmp_path, "outside", "outside", [])
    (root / "escape").symlink_to(external, target_is_directory=True)
    with pytest.raises(TraceError, match="Invalid run path"):
        dashboard._safe_run_path(root, "../outside")
    with pytest.raises(TraceError):
        dashboard._safe_run_path(root, "escape")


def test_detail_separates_finalized_structure_from_zero_messages(
    tmp_path: Path, monkeypatch
) -> None:
    run = make_run(tmp_path, "run", "empty-run", ["/expected"])
    monkeypatch.setattr(
        dashboard,
        "summarize_mcap",
        lambda _path: {
            "message_count": 0,
            "log_time_start_ns": None,
            "log_time_end_ns": None,
            "files": [],
        },
    )
    result = dashboard._run_detail(run)
    assert result["validation"]["valid"] is True
    assert result["summary"]["message_count"] == 0
    assert any("zero messages" in item["text"] for item in result["quality"])
    assert any("/expected" in item["text"] for item in result["quality"])


def test_detail_reports_optional_summary_unavailability(tmp_path: Path, monkeypatch) -> None:
    run = make_run(tmp_path, "run", "summary-unavailable", ["/tf"])

    def no_summary(_path: Path):
        raise TraceError("install the optional mcap dependency")

    monkeypatch.setattr(dashboard, "summarize_mcap", no_summary)
    result = dashboard._run_detail(run)
    assert result["validation"]["valid"] is True
    assert result["summary"] is None
    assert any(item["level"] == "unavailable" for item in result["quality"])


def test_list_summary_reports_message_counts_and_rates(tmp_path: Path, monkeypatch) -> None:
    run = make_run(tmp_path, "run", "counted-run", ["/tf"])
    monkeypatch.setattr(
        dashboard,
        "summarize_mcap",
        lambda _path: {
            "message_count": 3,
            "log_time_start_ns": 100,
            "log_time_end_ns": 200,
            "files": [
                {
                    "topics": [
                        {"name": "/tf", "message_count": 2},
                        {"name": "/odom", "message_count": 1},
                    ]
                }
            ],
        },
    )
    result = dashboard._list_summary(run)
    assert result["summary_available"] is True
    assert result["message_count"] == 3
    assert result["topic_count"] == 2
    assert result["topic_counts"] == {"/tf": 2, "/odom": 1}
    assert result["rates_hz"] == {"/tf": 20_000_000.0, "/odom": 10_000_000.0}


def test_checked_summary_rejects_mcap_symlink(tmp_path: Path) -> None:
    run = make_run(tmp_path, "run", "symlink-run", [])
    segment = run / "bag" / "segment.mcap"
    outside = tmp_path / "outside.mcap"
    outside.write_bytes(b"private external file")
    segment.unlink()
    segment.symlink_to(outside)
    with pytest.raises(TraceError, match="symlink"):
        dashboard._checked_summary(run)


def test_page_is_bundled_and_documents_local_read_only_scope() -> None:
    page = dashboard.files("ros2_trace").joinpath("dashboard.html").read_text(encoding="utf-8")
    assert "LOCAL ONLY" in page
    assert "Compare runs" in page
    assert "Preflight" in page
