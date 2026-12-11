import json
import os
import subprocess
import sys
from pathlib import Path


def _make_executable(path: Path, content: str) -> None:
    path.write_text(content, encoding="utf-8")
    path.chmod(0o755)


def test_record_inspect_compare_view_and_replay_without_ros_install(tmp_path: Path) -> None:
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    _make_executable(
        bin_dir / "ros2",
        "#!/usr/bin/env python3\n"
        "import pathlib, signal, sys, time\n"
        "args = sys.argv[1:]\n"
        "if args[:2] == ['bag', 'record']:\n"
        "    out = pathlib.Path(args[args.index('--output') + 1])\n"
        "    out.mkdir(parents=True, exist_ok=True)\n"
        "    (out / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\\n')\n"
        "    (out / 'segment.mcap').write_bytes(b'MCAP-demo')\n"
        "    running = True\n"
        "    def stop(_sig, _frame):\n"
        "        global running\n"
        "        running = False\n"
        "    signal.signal(signal.SIGINT, stop)\n"
        "    while running: time.sleep(0.01)\n"
        "    sys.exit(0)\n"
        "elif args[:2] == ['bag', 'play']:\n"
        "    sys.exit(0)\n"
        "elif args[:2] == ['bag', '--help']:\n"
        "    print('rosbag2 help')\n"
        "    sys.exit(0)\n"
        "elif args[:2] == ['bag', 'info']:\n"
        "    print('fake bag info')\n"
        "    sys.exit(0)\n"
        "sys.exit(2)\n",
    )
    marker = tmp_path / "rerun-args.json"
    _make_executable(
        bin_dir / "rerun",
        "#!/usr/bin/env python3\n"
        "import json, os, sys\n"
        "open(os.environ['RERUN_MARKER'], 'w').write(json.dumps(sys.argv[1:]))\n",
    )

    env = os.environ.copy()
    env["PATH"] = str(bin_dir) + os.pathsep + env.get("PATH", "")
    env["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
    env["RERUN_MARKER"] = str(marker)
    run_dir = tmp_path / "runs" / "smoke-001"

    record = subprocess.run(
        [
            sys.executable,
            "-m",
            "ros2_trace",
            "record",
            "--output",
            str(run_dir),
            "--topic",
            "/tf",
            "--duration",
            "0.15",
            "--host-telemetry",
            "--telemetry-interval",
            "0.1",
        ],
        env=env,
        text=True,
        capture_output=True,
        timeout=5,
        check=False,
    )
    assert record.returncode == 0, record.stderr
    manifest = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    assert manifest["status"] == "complete"
    assert manifest["stop_reason"] == "duration_reached"
    assert manifest["recording"]["topics"] == ["/tf"]
    assert any(item["kind"] == "mcap" for item in manifest["artifacts"])
    assert any(item["kind"] == "host_telemetry" for item in manifest["artifacts"])
    assert manifest["host_telemetry_result"]["sample_count"] >= 1
    assert (run_dir / "host-telemetry.jsonl").is_file()

    inspect = subprocess.run(
        [sys.executable, "-m", "ros2_trace", "inspect", str(run_dir)],
        env=env,
        text=True,
        capture_output=True,
        check=True,
    )
    assert json.loads(inspect.stdout)["status"] == "complete"

    view = subprocess.run(
        [sys.executable, "-m", "ros2_trace", "view", str(run_dir)],
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    assert view.returncode == 0, view.stderr
    assert json.loads(marker.read_text(encoding="utf-8")) == [str(run_dir / "bag" / "segment.mcap")]

    replay = subprocess.run(
        [sys.executable, "-m", "ros2_trace", "replay", str(run_dir), "--rate", "1.5"],
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    assert replay.returncode == 0, replay.stderr

    candidate = tmp_path / "runs" / "smoke-002"
    candidate_manifest = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
    candidate_manifest["run_id"] = "smoke-002"
    candidate_manifest["recording"]["topics"] = ["/tf", "/odom"]
    candidate.mkdir()
    (candidate / "run.json").write_text(json.dumps(candidate_manifest), encoding="utf-8")
    compare = subprocess.run(
        [sys.executable, "-m", "ros2_trace", "compare", str(run_dir), str(candidate)],
        env=env,
        text=True,
        capture_output=True,
        check=True,
    )
    comparison = json.loads(compare.stdout)
    assert comparison["same_topics"] is False
    assert comparison["right_only_topics"] == ["/odom"]


def test_event_cli_appends_to_recording_run_only(tmp_path: Path) -> None:
    env = os.environ.copy()
    env["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "src")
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

    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "ros2_trace",
            "event",
            str(run_dir),
            "--model",
            "detector-v1",
            "--latency-ms",
            "8.25",
            "--input-timestamp-ns",
            "123456",
            "--status",
            "success",
        ],
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    event = json.loads(result.stdout)
    assert event["model_id"] == "detector-v1"
    assert event["input_timestamp_ns"] == 123456
    assert json.loads((run_dir / "inference-events.jsonl").read_text().splitlines()[0]) == event

    manifest["status"] = "complete"
    manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
    rejected = subprocess.run(
        [
            sys.executable,
            "-m",
            "ros2_trace",
            "event",
            str(run_dir),
            "--model",
            "detector-v1",
            "--latency-ms",
            "8.25",
        ],
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )
    assert rejected.returncode == 2
    assert "while a run is recording" in rejected.stderr
