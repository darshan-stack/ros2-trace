"""Opt-in integration test against a sourced real ROS 2 installation.

Set ROS2_TRACE_RUN_REAL_INTEGRATION=1 and RMW_IMPLEMENTATION explicitly to run.
"""

from __future__ import annotations

import json
import os
import random
import shutil
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path
from typing import Any

import pytest

from ros2_trace.core import summarize_mcap, validate_run

_RUN_REAL = os.environ.get("ROS2_TRACE_RUN_REAL_INTEGRATION") == "1"


@pytest.mark.integration
@pytest.mark.skipif(
    not _RUN_REAL,
    reason="set ROS2_TRACE_RUN_REAL_INTEGRATION=1 to run the isolated ROS 2 integration test",
)
def test_real_ros2_record_validate_summarize_and_replay(tmp_path: Path) -> None:
    rclpy = pytest.importorskip("rclpy", reason="requires a sourced ROS 2 Python environment")
    string_module = pytest.importorskip("std_msgs.msg", reason="requires ros-std-msgs")
    pytest.importorskip("mcap", reason="install ros2-trace[mcap] for integration summaries")
    if not os.environ.get("ROS_DISTRO"):
        pytest.skip("ROS_DISTRO is not set; source a ROS 2 distribution first")
    rmw = os.environ.get("RMW_IMPLEMENTATION")
    if not rmw:
        pytest.skip("set RMW_IMPLEMENTATION explicitly to record which RMW is under test")
    if not shutil.which("ros2"):
        pytest.skip("ros2 executable is not on PATH")

    domain_value = os.environ.get("ROS2_TRACE_INTEGRATION_DOMAIN_ID")
    if domain_value is None:
        domain_id = random.SystemRandom().randint(20, 220)
    else:
        try:
            domain_id = int(domain_value)
        except ValueError as exc:
            pytest.fail(f"ROS2_TRACE_INTEGRATION_DOMAIN_ID must be an integer: {exc}")
        if not 0 <= domain_id <= 232:
            pytest.fail("ROS2_TRACE_INTEGRATION_DOMAIN_ID must be between 0 and 232")

    prior_domain = os.environ.get("ROS_DOMAIN_ID")
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    node = None
    executor = None
    spin_thread = None
    rclpy_initialized = False
    try:
        rclpy.init(args=None)
        rclpy_initialized = True
        String = string_module.String
        topic = f"/ros2_trace_integration_{uuid.uuid4().hex}"
        node = rclpy.create_node(f"ros2_trace_integration_{uuid.uuid4().hex[:12]}")
        publisher = node.create_publisher(String, topic, 10)
        received: list[str] = []
        sequence = 0

        def publish_message() -> None:
            nonlocal sequence
            message = String()
            message.data = f"ros2-trace-integration-{sequence}"
            sequence += 1
            publisher.publish(message)

        from rclpy.executors import SingleThreadedExecutor

        executor = SingleThreadedExecutor()
        executor.add_node(node)
        timer = node.create_timer(0.02, publish_message)
        spin_thread = threading.Thread(target=executor.spin, name="ros2-trace-integration-spin")
        spin_thread.start()
        time.sleep(0.5)

        run_dir = tmp_path / "real-ros2-run"
        env = os.environ.copy()
        env["ROS_DOMAIN_ID"] = str(domain_id)
        record_result = subprocess.run(
            [
                sys.executable,
                "-m",
                "ros2_trace",
                "record",
                "--output",
                str(run_dir),
                "--topic",
                topic,
                "--duration",
                "3",
            ],
            env=env,
            text=True,
            capture_output=True,
            timeout=30,
            check=False,
        )
        record_log = run_dir / "record.log"
        record_log_text = (
            record_log.read_text(encoding="utf-8") if record_log.exists() else "(missing)"
        )
        record_failure = (
            f"record failed for ROS_DISTRO={os.environ['ROS_DISTRO']} "
            f"RMW_IMPLEMENTATION={rmw} domain={domain_id}\n"
            f"stdout:\n{record_result.stdout}\nstderr:\n{record_result.stderr}\n"
            f"record.log:\n{record_log_text}"
        )
        assert record_result.returncode == 0, record_failure

        manifest: dict[str, Any] = json.loads((run_dir / "run.json").read_text(encoding="utf-8"))
        assert manifest["status"] == "complete"
        assert manifest["recording"]["topics"] == [topic]
        assert manifest["host_context"]["ros_distro"] == os.environ["ROS_DISTRO"]
        assert manifest["host_context"]["rmw_implementation"] == rmw
        assert validate_run(run_dir)["valid"] is True
        summary = summarize_mcap(run_dir)
        topic_summary = {
            item["name"]: item["message_count"] for item in summary["files"][0]["topics"]
        }
        assert topic_summary.get(topic, 0) > 0

        timer.cancel()
        node.destroy_publisher(publisher)
        _subscription = node.create_subscription(
            String, topic, lambda message: received.append(message.data), 10
        )
        time.sleep(0.5)
        replay_result = subprocess.run(
            [sys.executable, "-m", "ros2_trace", "replay", str(run_dir), "--rate", "5"],
            env=env,
            text=True,
            capture_output=True,
            timeout=30,
            check=False,
        )
        assert replay_result.returncode == 0, (
            f"replay failed for ROS_DISTRO={os.environ['ROS_DISTRO']} "
            f"RMW_IMPLEMENTATION={rmw} domain={domain_id}\n"
            f"stdout:\n{replay_result.stdout}\nstderr:\n{replay_result.stderr}"
        )
        assert received, f"replay delivered no messages for topic {topic} on domain {domain_id}"
        assert all(value.startswith("ros2-trace-integration-") for value in received)
        print(
            f"Validated real ROS 2 capture/replay: distro={os.environ['ROS_DISTRO']} "
            f"rmw={rmw} domain={domain_id} messages={summary['message_count']} "
            f"replayed={len(received)}"
        )
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if spin_thread is not None:
            spin_thread.join(timeout=3.0)
        if node is not None:
            node.destroy_node()
        if rclpy_initialized:
            rclpy.shutdown()
        if prior_domain is None:
            os.environ.pop("ROS_DOMAIN_ID", None)
        else:
            os.environ["ROS_DOMAIN_ID"] = prior_domain
