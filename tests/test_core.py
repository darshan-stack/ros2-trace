import json
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import pytest

from ros2_trace.core import (
    TraceError,
    _artifact_inventory,
    _run_lock,
    _signal_process,
    append_inference_event,
    build_record_command,
    compare_runs,
    load_manifest,
    read_topics_file,
    record_run,
    replay,
    resolve_bag_path,
    summarize_mcap,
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


@pytest.mark.parametrize("duration", [float("nan"), float("inf"), float("-inf")])
def test_record_run_rejects_non_finite_duration(tmp_path: Path, duration: float) -> None:
    with pytest.raises(TraceError, match="finite number"):
        record_run(tmp_path / "run", ["/tf"], all_topics=False, duration=duration)
    assert not (tmp_path / "run").exists()


@pytest.mark.parametrize("rate", [float("nan"), float("inf"), float("-inf")])
def test_replay_rejects_non_finite_rate(tmp_path: Path, rate: float) -> None:
    with pytest.raises(TraceError, match="finite number"):
        replay(tmp_path / "missing", rate=rate)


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


def test_append_inference_event_writes_jsonl_only_for_active_run(tmp_path: Path) -> None:
    run_dir = tmp_path / "active"
    run_dir.mkdir()
    manifest = {
        "schema_version": 1,
        "run_id": "active",
        "status": "recording",
        "started_at": "2026-12-11T00:00:00Z",
        "recording": {},
        "bag_path": "bag",
    }
    (run_dir / "run.json").write_text(json.dumps(manifest), encoding="utf-8")

    event = append_inference_event(
        run_dir,
        model_id="vision-v3",
        latency_ms=12.3456789,
        status="success",
        input_timestamp_ns=123456789,
    )

    lines = (run_dir / "inference-events.jsonl").read_text(encoding="utf-8").splitlines()
    assert len(lines) == 1
    assert json.loads(lines[0]) == event
    assert event["event_type"] == "inference"
    assert event["model_id"] == "vision-v3"
    assert event["latency_ms"] == 12.345679
    assert event["input_timestamp_ns"] == 123456789

    manifest["status"] = "complete"
    (run_dir / "run.json").write_text(json.dumps(manifest), encoding="utf-8")
    with pytest.raises(TraceError, match="while a run is recording"):
        append_inference_event(run_dir, "vision-v3", 4.2)
    assert len((run_dir / "inference-events.jsonl").read_text(encoding="utf-8").splitlines()) == 1


@pytest.mark.parametrize(
    ("model_id", "latency_ms", "status", "input_timestamp_ns"),
    [
        ("", 1.0, "success", None),
        ("model", -1.0, "success", None),
        ("model", float("inf"), "success", None),
        ("model", 1.0, "unknown", None),
        ("model", 1.0, "success", -1),
    ],
)
def test_append_inference_event_rejects_invalid_values(
    tmp_path: Path,
    model_id: str,
    latency_ms: float,
    status: str,
    input_timestamp_ns: int | None,
) -> None:
    run_dir = tmp_path / "active"
    run_dir.mkdir()
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "run_id": "active",
                "status": "recording",
                "started_at": "2026-12-11T00:00:00Z",
                "recording": {},
                "bag_path": "bag",
            }
        ),
        encoding="utf-8",
    )
    with pytest.raises(TraceError):
        append_inference_event(
            run_dir,
            model_id,
            latency_ms,
            status=status,
            input_timestamp_ns=input_timestamp_ns,
        )
    assert not (run_dir / "inference-events.jsonl").exists()


def test_append_inference_event_refuses_symlinked_sidecar(tmp_path: Path) -> None:
    run_dir = tmp_path / "active"
    run_dir.mkdir()
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "run_id": "active",
                "status": "recording",
                "started_at": "2026-12-11T00:00:00Z",
                "recording": {},
                "bag_path": "bag",
            }
        ),
        encoding="utf-8",
    )
    target = tmp_path / "external.jsonl"
    target.write_text("", encoding="utf-8")
    (run_dir / "inference-events.jsonl").symlink_to(target)
    with pytest.raises(TraceError, match="symlinked"):
        append_inference_event(run_dir, "model", 1.0)


def test_artifact_inventory_includes_safe_sidecars(tmp_path: Path) -> None:
    run_dir = tmp_path / "run"
    bag_dir = run_dir / "bag"
    bag_dir.mkdir(parents=True)
    (bag_dir / "metadata.yaml").write_text("metadata", encoding="utf-8")
    (bag_dir / "data.mcap").write_bytes(b"mcap")
    (run_dir / "host-telemetry.jsonl").write_text("{}\n", encoding="utf-8")
    (run_dir / "inference-events.jsonl").write_text("{}\n", encoding="utf-8")

    artifacts = _artifact_inventory(bag_dir, run_dir)
    assert [item["kind"] for item in artifacts] == [
        "mcap",
        "rosbag2_metadata",
        "host_telemetry",
        "inference_events",
    ]
    assert all(item["size_bytes"] > 0 for item in artifacts)


def test_inference_append_waits_for_manifest_finalization_lock(tmp_path: Path) -> None:
    run_dir = tmp_path / "active"
    run_dir.mkdir()
    manifest = {
        "schema_version": 1,
        "run_id": "active",
        "status": "recording",
        "started_at": "2026-12-11T00:00:00Z",
        "recording": {},
        "bag_path": "bag",
    }
    manifest_path = run_dir / "run.json"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")

    with ThreadPoolExecutor(max_workers=1) as executor:
        with _run_lock(run_dir):
            future = executor.submit(append_inference_event, run_dir, "model", 1.0)
            time.sleep(0.05)
            assert not future.done()
            manifest["status"] = "complete"
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
        with pytest.raises(TraceError, match="while a run is recording"):
            future.result(timeout=2)
    assert not (run_dir / "inference-events.jsonl").exists()


@pytest.mark.skipif(sys.platform != "linux", reason="Linux /proc and POSIX process-group behavior")
def test_signal_process_escalates_after_flush_timeout(tmp_path: Path) -> None:
    ready = tmp_path / "ready"
    child_pid_file = tmp_path / "child-pid"
    process = subprocess.Popen(
        [
            sys.executable,
            "-c",
            "import os, pathlib, signal, sys, time\n"
            "child = os.fork()\n"
            "signal.signal(signal.SIGINT, signal.SIG_IGN)\n"
            "pathlib.Path(sys.argv[1]).touch()\n"
            "if child == 0:\n"
            "    signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
            "    child_pid_path = pathlib.Path(sys.argv[2])\n"
            "    temporary_path = child_pid_path.with_suffix('.tmp')\n"
            "    temporary_path.write_text(str(os.getpid()))\n"
            "    temporary_path.replace(child_pid_path)\n"
            "    while True: time.sleep(1)\n"
            "while True: time.sleep(1)\n",
            str(ready),
            str(child_pid_file),
        ],
        start_new_session=True,
    )
    try:
        for _ in range(200):
            if ready.exists() or process.poll() is not None:
                break
            time.sleep(0.01)
        for _ in range(200):
            if child_pid_file.exists() or process.poll() is not None:
                break
            time.sleep(0.01)
        assert ready.is_file()
        child_pid = int(child_pid_file.read_text())

        return_code = _signal_process(process, timeout=0.05)

        assert return_code == -signal.SIGTERM
        assert process.poll() == -signal.SIGTERM
        for _ in range(100):
            try:
                state = Path(f"/proc/{child_pid}/stat").read_text().split()[2]
            except FileNotFoundError:
                break
            if state == "Z":
                break
            time.sleep(0.01)
        else:
            pytest.fail("recording child process remained alive after forced shutdown")
    finally:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        if process.poll() is None:
            process.wait()



def test_summarize_mcap_includes_message_schema_types(tmp_path: Path) -> None:
    writer_module = pytest.importorskip("mcap.writer")
    path = tmp_path / "cloud.mcap"
    with path.open("wb") as stream:
        writer = writer_module.Writer(stream)
        writer.start()
        schema_id = writer.register_schema(
            "sensor_msgs/msg/PointCloud2", "ros2msg", b"PointCloud2 schema"
        )
        channel_id = writer.register_channel("/lidar/points", "cdr", schema_id)
        writer.add_message(channel_id, log_time=10, data=b"cloud", publish_time=10)
        writer.finish()

    result = summarize_mcap(path)

    assert result["files"][0]["topics"] == [
        {
            "name": "/lidar/points",
            "message_count": 1,
            "message_types": ["sensor_msgs/msg/PointCloud2"],
        }
    ]


@pytest.mark.parametrize(
    ("recording", "artifacts", "message"),
    [
        ([], [], "recording must be an object"),
        ({"topics": "not-an-array"}, [], "topics must be an array"),
        ({}, [{"path": "bag/a.mcap", "size_bytes": True, "kind": "mcap"}], "invalid size_bytes"),
    ],
)
def test_load_manifest_rejects_malformed_nested_data(
    tmp_path: Path, recording, artifacts, message: str
) -> None:
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    payload = {
        "schema_version": 1,
        "run_id": "run",
        "status": "complete",
        "started_at": "now",
        "recording": recording,
        "bag_path": "bag",
        "artifacts": artifacts,
    }
    (run_dir / "run.json").write_text(json.dumps(payload), encoding="utf-8")
    with pytest.raises(TraceError, match=message):
        load_manifest(run_dir)
