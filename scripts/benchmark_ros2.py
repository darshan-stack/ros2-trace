#!/usr/bin/env python3
"""Measure a simple ROS publisher baseline against ros2-trace capture.

Run from a sourced ROS 2 environment after installing `.[mcap,benchmark]`.
This is a repeatable workload harness, not a substitute for target-hardware qualification.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import random
import signal
import subprocess
import sys
import time
import uuid
from pathlib import Path
from typing import Any


def _write_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(data, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _publisher_worker(args: argparse.Namespace) -> int:
    import rclpy
    from std_msgs.msg import String

    node = None
    initialized = False
    sent = 0
    actual_duration = 0.0
    try:
        rclpy.init(args=None)
        initialized = True
        node = rclpy.create_node(f"ros2_trace_bench_{uuid.uuid4().hex[:12]}")
        publisher = node.create_publisher(String, args.topic, 10)
        startup_deadline = time.monotonic() + args.discovery_timeout
        while args.wait_for_subscriber and node.count_subscribers(args.topic) == 0:
            if time.monotonic() >= startup_deadline:
                raise TimeoutError(f"No ROS subscriber discovered for {args.topic}")
            rclpy.spin_once(node, timeout_sec=0.05)

        start = time.monotonic()
        deadline = start + args.duration
        next_tick = start
        period = 1.0 / args.rate
        body = "x" * (args.payload_bytes - 16)
        while time.monotonic() < deadline:
            message = String()
            message.data = f"{sent:016d}{body}"
            publisher.publish(message)
            sent += 1
            next_tick += period
            sleep_for = next_tick - time.monotonic()
            if sleep_for > 0:
                time.sleep(sleep_for)
        actual_duration = time.monotonic() - start
        node.destroy_publisher(publisher)
    finally:
        if node is not None:
            node.destroy_node()
        if initialized:
            rclpy.shutdown()
        _write_json(
            Path(args.result),
            {
                "sent_messages": sent,
                "publisher_elapsed_seconds": round(actual_duration, 6),
                "achieved_rate_hz": round(sent / actual_duration, 3) if actual_duration else 0.0,
                "requested_duration_seconds": args.duration,
                "requested_rate_hz": args.rate,
                "payload_bytes": args.payload_bytes,
                "topic": args.topic,
            },
        )
    return 0


class ProcessTreeSampler:
    """Sample CPU time and peak aggregate RSS for a process and its descendants."""

    def __init__(self, pid: int) -> None:
        import psutil

        self._psutil = psutil
        self._root_pid = pid
        self._cpu_by_identity: dict[tuple[int, float], float] = {}
        self._peak_rss_bytes = 0

    def sample(self) -> None:
        psutil = self._psutil
        try:
            root = psutil.Process(self._root_pid)
            processes = [root, *root.children(recursive=True)]
        except psutil.NoSuchProcess:
            processes = []
        current_rss = 0
        for process in processes:
            try:
                identity = (process.pid, process.create_time())
                cpu = process.cpu_times()
                self._cpu_by_identity[identity] = max(
                    self._cpu_by_identity.get(identity, 0.0), cpu.user + cpu.system
                )
                current_rss += process.memory_info().rss
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                continue
        self._peak_rss_bytes = max(self._peak_rss_bytes, current_rss)

    def result(self) -> dict[str, float | int]:
        self.sample()
        return {
            "cpu_seconds_sampled": round(sum(self._cpu_by_identity.values()), 6),
            "peak_tree_rss_bytes_sampled": self._peak_rss_bytes,
        }


def _run_publisher(
    *,
    topic: str,
    rate: float,
    duration: float,
    payload_bytes: int,
    result_path: Path,
    env: dict[str, str],
    wait_for_subscriber: bool,
) -> tuple[dict[str, Any], dict[str, float | int]]:
    result_path.unlink(missing_ok=True)
    command = [
        sys.executable,
        str(Path(__file__).resolve()),
        "--publisher-worker",
        "--topic",
        topic,
        "--rate",
        str(rate),
        "--duration",
        str(duration),
        "--payload-bytes",
        str(payload_bytes),
        "--result",
        str(result_path),
    ]
    if wait_for_subscriber:
        command.append("--wait-for-subscriber")
    process = subprocess.Popen(
        command, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    sampler = ProcessTreeSampler(process.pid)
    deadline = time.monotonic() + duration + 60
    while process.poll() is None:
        sampler.sample()
        if time.monotonic() > deadline:
            process.kill()
            stdout, stderr = process.communicate()
            raise TimeoutError(f"publisher timed out\nstdout:\n{stdout}\nstderr:\n{stderr}")
        time.sleep(0.1)
    stdout, stderr = process.communicate()
    if process.returncode != 0:
        raise RuntimeError(
            f"publisher failed ({process.returncode})\nstdout:\n{stdout}\nstderr:\n{stderr}"
        )
    if not result_path.is_file():
        raise RuntimeError("publisher exited without writing its result JSON")
    return json.loads(result_path.read_text(encoding="utf-8")), sampler.result()


def _run_case(
    *,
    mode: str,
    output: Path,
    topic: str,
    rate: float,
    duration: float,
    payload_bytes: int,
    rmw: str,
) -> dict[str, Any]:
    domain = random.SystemRandom().randint(30, 220)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain)
    env["RMW_IMPLEMENTATION"] = rmw
    result_path = output.parent / f"{output.stem}-{mode}-publisher.json"
    started = time.monotonic()
    publisher_metrics: dict[str, float | int]
    capture_metrics: dict[str, float | int] = {
        "cpu_seconds_sampled": 0.0,
        "peak_tree_rss_bytes_sampled": 0,
    }
    stop_flush_seconds: float | None = None
    run_dir: Path | None = None

    if mode == "baseline":
        publisher_result, publisher_metrics = _run_publisher(
            topic=topic,
            rate=rate,
            duration=duration,
            payload_bytes=payload_bytes,
            result_path=result_path,
            env=env,
            wait_for_subscriber=False,
        )
    else:
        run_dir = output.parent / f"{output.stem}-capture-run"
        if run_dir.exists():
            raise FileExistsError(f"refusing to overwrite benchmark bag directory: {run_dir}")
        log_path = output.parent / f"{output.stem}-recorder-cli.log"
        log_stream = log_path.open("w", encoding="utf-8")
        recorder = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "ros2_trace",
                "record",
                "--output",
                str(run_dir),
                "--topic",
                topic,
            ],
            env=env,
            stdout=log_stream,
            stderr=subprocess.STDOUT,
            text=True,
        )
        recorder_sampler = ProcessTreeSampler(recorder.pid)
        try:
            publisher_result, publisher_metrics = _run_publisher(
                topic=topic,
                rate=rate,
                duration=duration,
                payload_bytes=payload_bytes,
                result_path=result_path,
                env=env,
                wait_for_subscriber=True,
            )
            stop_started = time.monotonic()
            recorder.send_signal(signal.SIGINT)
            stop_deadline = stop_started + 60
            while recorder.poll() is None:
                recorder_sampler.sample()
                if time.monotonic() >= stop_deadline:
                    recorder.kill()
                    recorder.wait()
                    raise TimeoutError("ros2-trace did not stop/finalize within 60 seconds")
                time.sleep(0.1)
            stop_flush_seconds = time.monotonic() - stop_started
            recorder_return_code = recorder.returncode
            recorder_metrics = recorder_sampler.result()
            capture_metrics = recorder_metrics
            if recorder_return_code != 0:
                raise RuntimeError(
                    f"ros2-trace record exited with {recorder_return_code}; see {log_path}"
                )
        finally:
            if recorder.poll() is None:
                recorder.kill()
                recorder.wait()
            log_stream.close()

    elapsed = time.monotonic() - started
    case: dict[str, Any] = {
        "mode": mode,
        "ros_domain_id": domain,
        "rmw_implementation": rmw,
        "topic": topic,
        "requested_rate_hz": rate,
        "requested_duration_seconds": duration,
        "payload_bytes": payload_bytes,
        "publisher": publisher_result,
        "publisher_process": publisher_metrics,
        "recorder_process": capture_metrics if mode == "capture" else None,
        "stop_flush_seconds": stop_flush_seconds,
        "case_elapsed_seconds": round(elapsed, 6),
    }
    if run_dir is not None:
        from ros2_trace.core import summarize_mcap, validate_run

        validation = validate_run(run_dir)
        if not validation.get("valid"):
            raise RuntimeError(f"recorded run validation failed: {validation}")
        summary = summarize_mcap(run_dir)
        topic_counts = {
            item["name"]: item["message_count"] for item in summary["files"][0]["topics"]
        }
        recorded_messages = topic_counts.get(topic, 0)
        if recorded_messages == 0:
            raise RuntimeError(f"MCAP contains no messages for benchmark topic {topic}")
        mcap_bytes = sum(path.stat().st_size for path in run_dir.rglob("*.mcap"))
        duration_observed = publisher_result["publisher_elapsed_seconds"]
        offered = publisher_result["sent_messages"]
        case.update(
            {
                "run_directory": str(run_dir),
                "run_validation": validation,
                "topic_message_counts": topic_counts,
                "recorded_messages": recorded_messages,
                "offered_messages": offered,
                "recorded_over_offered_percent": round(100 * recorded_messages / offered, 3)
                if offered
                else 0.0,
                "recorded_payload_mib_per_second": round(
                    recorded_messages * payload_bytes / duration_observed / (1024 * 1024), 6
                )
                if duration_observed
                else 0.0,
                "mcap_bytes": mcap_bytes,
                "mcap_mib_per_second": round(
                    mcap_bytes / duration_observed / (1024 * 1024), 6
                )
                if duration_observed
                else 0.0,
            }
        )
    result_path.unlink(missing_ok=True)
    return case


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output", type=Path, help="JSON report path; default is a timestamped artifacts file"
    )
    parser.add_argument("--topic", default=f"/ros2_trace_bench_{uuid.uuid4().hex[:12]}")
    parser.add_argument("--rate", type=float, default=100.0, help="requested publisher rate in Hz")
    parser.add_argument(
        "--duration", type=float, default=30.0, help="publisher active duration in seconds"
    )
    parser.add_argument(
        "--payload-bytes", type=int, default=256, help="String payload bytes; minimum 16"
    )
    parser.add_argument("--rmw", default=os.environ.get("RMW_IMPLEMENTATION"))
    parser.add_argument("--publisher-worker", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--result", help=argparse.SUPPRESS)
    parser.add_argument("--wait-for-subscriber", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--discovery-timeout", type=float, default=60.0, help=argparse.SUPPRESS)
    return parser


def main() -> int:
    parser = _build_parser()
    args = parser.parse_args()
    if args.publisher_worker:
        if not args.result:
            parser.error("publisher worker requires --result")
        return _publisher_worker(args)

    if not os.environ.get("ROS_DISTRO"):
        parser.error("source a ROS 2 distribution first; ROS_DISTRO is unset")
    if not args.rmw:
        parser.error("set RMW_IMPLEMENTATION or pass --rmw explicitly")
    if args.rate <= 0 or args.duration <= 0 or args.payload_bytes < 16:
        parser.error("rate/duration must be positive and payload-bytes must be at least 16")
    try:
        import mcap  # noqa: F401
        import psutil  # noqa: F401
        import rclpy  # noqa: F401
    except ImportError as exc:
        parser.error(f"install project extras and ROS Python packages before benchmarking: {exc}")

    output = args.output or Path("artifacts/benchmarks") / (
        f"ros2-trace-{time.strftime('%Y%m%d-%H%M%S')}.json"
    )
    output = output.expanduser().resolve()
    if output.exists():
        parser.error(f"report already exists; refusing to overwrite: {output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    if args.topic == "/ros2_trace_bench":
        args.topic = f"/ros2_trace_bench_{uuid.uuid4().hex[:12]}"

    baseline = _run_case(
        mode="baseline",
        output=output,
        topic=args.topic,
        rate=args.rate,
        duration=args.duration,
        payload_bytes=args.payload_bytes,
        rmw=args.rmw,
    )
    capture = _run_case(
        mode="capture",
        output=output,
        topic=args.topic,
        rate=args.rate,
        duration=args.duration,
        payload_bytes=args.payload_bytes,
        rmw=args.rmw,
    )
    report = {
        "schema_version": 1,
        "created_at_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "host": {
            "os": platform.platform(),
            "architecture": platform.machine(),
            "python": platform.python_version(),
            "ros_distro": os.environ["ROS_DISTRO"],
            "rmw_implementation": args.rmw,
        },
        "workload": {
            "topic": args.topic,
            "requested_rate_hz": args.rate,
            "duration_seconds": args.duration,
            "payload_bytes": args.payload_bytes,
            "qos": "std_msgs/msg/String with depth 10",
        },
        "baseline": baseline,
        "capture": capture,
        "notes": [
            "Publisher-only baseline and capture are separate trials; run at least three "
            "repetitions.",
            "Process CPU/RSS values are sampled and may miss short-lived peaks or work "
            "between samples.",
            "Publisher offers are attempted publish calls; compare with rosbag2 MCAP counts "
            "as a practical loss indicator.",
            "This synthetic String workload does not represent image, point-cloud, or "
            "robot-specific serialization costs.",
        ],
    }
    _write_json(output, report)
    print(json.dumps({"report": str(output), "capture": capture}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
