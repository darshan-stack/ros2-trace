import json
import multiprocessing
import socket
import time
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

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



def test_pointcloud2_message_type_recognition() -> None:
    assert dashboard._is_point_cloud2_type("sensor_msgs/msg/PointCloud2")
    assert dashboard._is_point_cloud2_type("sensor_msgs/PointCloud2")
    assert dashboard._is_point_cloud2_type("sensor_msgs::msg::dds_::PointCloud2_")
    assert not dashboard._is_point_cloud2_type("sensor_msgs/msg/PointCloud")


def test_run_detail_exposes_pointcloud_types_from_mcap_schema(
    tmp_path: Path, monkeypatch
) -> None:
    run = make_run(tmp_path, "run", "lidar-run", ["/lidar/points"])
    monkeypatch.setattr(
        dashboard,
        "summarize_mcap",
        lambda _path: {
            "message_count": 4,
            "log_time_start_ns": 100,
            "log_time_end_ns": 200,
            "files": [
                {
                    "topics": [
                        {
                            "name": "/lidar/points",
                            "message_count": 4,
                            "message_types": ["sensor_msgs/msg/PointCloud2"],
                        }
                    ]
                }
            ],
        },
    )

    result = dashboard._run_detail(run)

    assert result["topics"] == [
        {
            "name": "/lidar/points",
            "expected": True,
            "message_count": 4,
            "message_types": ["sensor_msgs/msg/PointCloud2"],
            "point_cloud": True,
            "rate_hz": 40_000_000.0,
        }
    ]


def test_launch_rerun_uses_selected_run_mcap_paths_without_a_shell(
    tmp_path: Path, monkeypatch
) -> None:
    run = make_run(tmp_path, "run", "lidar-run", ["/lidar/points"])
    captured: dict[str, object] = {}

    class FakeProcess:
        pid = 4321

    def fake_popen(command, **kwargs):
        captured["command"] = command
        captured["kwargs"] = kwargs
        return FakeProcess()

    monkeypatch.setattr(dashboard.shutil, "which", lambda name: "/usr/bin/rerun")
    monkeypatch.setattr(dashboard.subprocess, "Popen", fake_popen)

    result = dashboard._launch_rerun(run)

    assert result == {"pid": 4321, "mcap_files": 1}
    assert captured["command"] == ["/usr/bin/rerun", str(run / "bag" / "segment.mcap")]
    assert captured["kwargs"]["stdin"] == dashboard.subprocess.DEVNULL
    assert captured["kwargs"]["stdout"] == dashboard.subprocess.DEVNULL
    assert captured["kwargs"]["stderr"] == dashboard.subprocess.DEVNULL
    assert "shell" not in captured["kwargs"]


def test_launch_rerun_rejects_external_mcap_symlink(tmp_path: Path, monkeypatch) -> None:
    run = make_run(tmp_path, "run", "lidar-run", [])
    segment = run / "bag" / "segment.mcap"
    outside = tmp_path / "outside.mcap"
    outside.write_bytes(b"outside")
    segment.unlink()
    segment.symlink_to(outside)
    monkeypatch.setattr(dashboard.shutil, "which", lambda name: "/usr/bin/rerun")

    with pytest.raises(TraceError, match="symlink"):
        dashboard._launch_rerun(run)


def test_launch_rerun_reports_missing_optional_viewer(tmp_path: Path, monkeypatch) -> None:
    run = make_run(tmp_path, "run", "lidar-run", [])
    monkeypatch.setattr(dashboard.shutil, "which", lambda name: None)

    with pytest.raises(dashboard.ViewerUnavailableError, match="rerun-sdk"):
        dashboard._launch_rerun(run)


def test_viewer_endpoint_enforces_origin_and_reports_missing_rerun(
    tmp_path: Path, monkeypatch
) -> None:
    make_run(tmp_path, "run", "lidar-run", ["/lidar/points"])
    monkeypatch.setenv("PATH", str(tmp_path / "empty-bin"))
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    server = multiprocessing.Process(target=dashboard.serve_dashboard, args=(tmp_path, port))
    server.start()
    base_url = f"http://127.0.0.1:{port}"
    try:
        for _ in range(100):
            try:
                with urlopen(base_url, timeout=0.2):
                    break
            except OSError:
                if not server.is_alive():
                    pytest.fail("dashboard server exited before becoming ready")
                time.sleep(0.02)
        else:
            pytest.fail("dashboard server did not become ready")

        body = json.dumps({"key": "run"}).encode()
        hostile = Request(
            f"{base_url}/api/viewer",
            data=body,
            headers={"Origin": "http://attacker.invalid", "Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(HTTPError) as rejected:
            urlopen(hostile, timeout=2)
        assert rejected.value.code == 403

        allowed = Request(
            f"{base_url}/api/viewer",
            data=body,
            headers={"Origin": base_url, "Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(HTTPError) as unavailable:
            urlopen(allowed, timeout=2)
        assert unavailable.value.code == 503
        assert "Rerun is not on PATH" in unavailable.value.read().decode()
    finally:
        server.terminate()
        server.join(timeout=3)



def test_lidar_comparison_reports_topic_metrics_and_tf_presence(monkeypatch) -> None:
    left = {
        "run_directory": "/runs/baseline",
        "topics": [
            {"name": "/lidar/points", "point_cloud": True, "message_count": 3},
            {"name": "/tf", "point_cloud": False, "message_count": 1},
        ],
    }
    right = {
        "run_directory": "/runs/candidate",
        "topics": [
            {"name": "/lidar/points", "point_cloud": True, "message_count": 4},
            {"name": "/tf_static", "point_cloud": False, "message_count": 1},
        ],
    }

    def summarize(path: Path):
        baseline = path.name == "baseline"
        return {
            "topics": [
                {
                    "name": "/lidar/points",
                    "message_count": 3 if baseline else 4,
                    "mean_message_size_bytes": 100.0 if baseline else 120.0,
                    "max_message_size_bytes": 150 if baseline else 180,
                    "mcap_log_rate_hz": 10.0 if baseline else 12.0,
                    "mean_intra_segment_log_time_gap_ns": 100_000_000.0
                    if baseline
                    else 80_000_000.0,
                    "max_intra_segment_log_time_gap_ns": 200_000_000
                    if baseline
                    else 150_000_000,
                    "pointcloud_validation": {
                        "decoded_message_count": 3 if baseline else 4,
                        "malformed_message_count": 0 if baseline else 1,
                        "issue_message_count": 0,
                        "empty_cloud_count": 0,
                        "geometry_validated": False,
                    },
                }
            ],
            "note": "MCAP log-time basis",
        }

    monkeypatch.setattr(dashboard, "summarize_pointcloud_mcap", summarize)

    result = dashboard._lidar_comparison(left, right)

    assert result["tf_topics"] == {"left": ["/tf"], "right": ["/tf_static"]}
    assert result["tf_available"] == {"left": True, "right": True}
    assert result["topics"][0]["metrics"]["mean_message_size_bytes"] == {
        "left": 100.0,
        "right": 120.0,
        "delta_right_minus_left": 20.0,
    }
    assert result["topics"][0]["metrics"]["message_count"]["delta_right_minus_left"] == 1
    assert result["topics"][0]["validation"]["left"]["decoded_message_count"] == 3
    assert result["topics"][0]["validation"]["right"]["malformed_message_count"] == 1
