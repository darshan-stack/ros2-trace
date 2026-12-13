"""Core operations for the local-first ROS 2 trace workflow."""

from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import signal
import subprocess
import tempfile
import time
from collections.abc import Iterator, Sequence
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .pointcloud import decode_pointcloud2
from .telemetry import HostTelemetryRecorder, host_context

try:
    import fcntl
except ImportError:  # pragma: no cover - ROS 2 target is Linux.
    fcntl = None

SCHEMA_VERSION = 1
MANIFEST_NAME = "run.json"


class _TerminationRequested(Exception):
    """Raised by the temporary SIGTERM handler to stop rosbag2 cleanly."""


class TraceError(RuntimeError):
    """An expected user-facing error in a ros2-trace operation."""


@contextmanager
def _run_lock(run_dir: Path) -> Iterator[None]:
    lock_path = run_dir / ".run.lock"
    flags = os.O_CREAT | os.O_RDWR | getattr(os, "O_NOFOLLOW", 0)
    descriptor = os.open(lock_path, flags, 0o600)
    try:
        if fcntl is not None:
            fcntl.flock(descriptor, fcntl.LOCK_EX)
        yield
    finally:
        if fcntl is not None:
            fcntl.flock(descriptor, fcntl.LOCK_UN)
        os.close(descriptor)


def utc_now() -> str:
    """Return an ISO-8601 UTC timestamp with a Z suffix."""
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    """Write JSON atomically so an interrupted process cannot leave a partial manifest."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, indent=2, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, path)
    except Exception:
        try:
            os.unlink(temporary_name)
        except FileNotFoundError:
            pass
        raise


def load_manifest(run_dir: Path) -> dict[str, Any]:
    manifest_path = run_dir / MANIFEST_NAME
    if not manifest_path.is_file():
        raise TraceError(f"No {MANIFEST_NAME} found in {run_dir}")
    try:
        data = json.loads(manifest_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise TraceError(f"Cannot read run manifest {manifest_path}: {exc}") from exc
    if (
        not isinstance(data, dict)
        or type(data.get("schema_version")) is not int
        or data.get("schema_version") != SCHEMA_VERSION
    ):
        raise TraceError(f"Unsupported or invalid manifest schema in {manifest_path}")
    if not isinstance(data.get("run_id"), str) or not data["run_id"]:
        raise TraceError(f"Run manifest has an invalid run_id in {manifest_path}")
    status = data.get("status")
    if not isinstance(status, str) or status not in {"recording", "complete", "failed"}:
        raise TraceError(f"Run manifest has an invalid status in {manifest_path}")
    if not isinstance(data.get("bag_path"), str) or not data["bag_path"]:
        raise TraceError(f"Run manifest has an invalid bag_path in {manifest_path}")
    if not isinstance(data.get("recording"), dict):
        raise TraceError(f"Run manifest recording must be an object in {manifest_path}")
    if "artifacts" in data:
        if not isinstance(data["artifacts"], list):
            raise TraceError(f"Run manifest artifacts must be an array in {manifest_path}")
        for index, artifact in enumerate(data["artifacts"]):
            if not isinstance(artifact, dict) or not isinstance(artifact.get("path"), str):
                raise TraceError(f"Run manifest artifact {index} is invalid in {manifest_path}")
            size = artifact.get("size_bytes")
            if isinstance(size, bool) or not isinstance(size, int) or size < 0:
                raise TraceError(
                    f"Run manifest artifact {index} has an invalid size_bytes in {manifest_path}"
                )
    if "topics" in data["recording"] and (
        not isinstance(data["recording"]["topics"], list)
        or any(not isinstance(topic, str) for topic in data["recording"]["topics"])
    ):
        raise TraceError(
            "Run manifest recording topics must be an array of strings "
            f"in {manifest_path}"
        )
    required = {"run_id", "status", "started_at", "recording", "bag_path"}
    missing = sorted(required - data.keys())
    if missing:
        raise TraceError(f"Run manifest is missing required fields: {', '.join(missing)}")
    return data


def _validated_topics(topics: Sequence[str]) -> list[str]:
    cleaned: list[str] = []
    seen: set[str] = set()
    for item in topics:
        topic = item.strip()
        if not topic:
            continue
        if topic.startswith("-") or any(ch.isspace() for ch in topic):
            raise TraceError(f"Invalid topic name: {topic!r}")
        if topic not in seen:
            cleaned.append(topic)
            seen.add(topic)
    return cleaned


def read_topics_file(path: Path) -> list[str]:
    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError as exc:
        raise TraceError(f"Cannot read topics file {path}: {exc}") from exc
    topics = [line.split("#", 1)[0].strip() for line in lines]
    topics = _validated_topics(topics)
    if not topics:
        raise TraceError(f"Topics file {path} contains no topics")
    return topics


def build_record_command(
    bag_dir: Path,
    topics: Sequence[str],
    all_topics: bool,
    use_sim_time: bool = False,
    qos_overrides: Path | None = None,
    storage_config: Path | None = None,
) -> list[str]:
    if all_topics == bool(topics):
        raise TraceError("Choose exactly one of explicit topics or --all")
    command = ["ros2", "bag", "record", "--storage", "mcap", "--output", str(bag_dir)]
    if all_topics:
        command.append("--all")
    else:
        command.extend(_validated_topics(topics))
    if use_sim_time:
        command.append("--use-sim-time")
    if qos_overrides:
        command.extend(["--qos-profile-overrides-path", str(qos_overrides)])
    if storage_config:
        command.extend(["--storage-config-file", str(storage_config)])
    return command


def _artifact_inventory(bag_dir: Path, run_dir: Path) -> list[dict[str, Any]]:
    artifacts: list[dict[str, Any]] = []
    if not bag_dir.exists():
        return artifacts
    for path in sorted(bag_dir.rglob("*")):
        if (
            path.is_file()
            and not path.is_symlink()
            and (path.suffix.lower() == ".mcap" or path.name == "metadata.yaml")
        ):
            artifacts.append(
                {
                    "path": path.relative_to(run_dir).as_posix(),
                    "size_bytes": path.stat().st_size,
                    "kind": "mcap" if path.suffix.lower() == ".mcap" else "rosbag2_metadata",
                }
            )
    sidecars = {
        "run-config.json": "run_config",
        "host-telemetry.jsonl": "host_telemetry",
        "inference-events.jsonl": "inference_events",
    }
    for name, kind in sidecars.items():
        path = run_dir / name
        if path.is_file() and not path.is_symlink():
            artifacts.append(
                {
                    "path": path.relative_to(run_dir).as_posix(),
                    "size_bytes": path.stat().st_size,
                    "kind": kind,
                }
            )
    artifacts.sort(key=lambda artifact: artifact["path"])
    return artifacts


def _signal_process(process: subprocess.Popen[bytes], timeout: float = 10.0) -> int:
    """Ask rosbag2 to flush and close, then force-stop only after a bounded wait."""
    if process.poll() is not None:
        return int(process.returncode or 0)
    try:
        if os.name == "posix":
            os.killpg(process.pid, signal.SIGINT)
        else:
            process.send_signal(signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        return process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        if os.name == "posix":
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
        else:
            process.terminate()
        try:
            return_code = process.wait(timeout=3.0)
        except subprocess.TimeoutExpired:
            if os.name == "posix":
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            else:
                process.kill()
            return process.wait()
        if os.name == "posix":
            # The CLI can exit while a recorder descendant remains in its session.
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        return return_code


@contextmanager
def _handle_sigterm() -> Iterator[None]:
    """Turn SIGTERM into a catchable request while recording on the main thread."""
    def request_stop(_signum: int, _frame: Any) -> None:
        raise _TerminationRequested()

    try:
        previous_handler = signal.getsignal(signal.SIGTERM)
        signal.signal(signal.SIGTERM, request_stop)
    except ValueError:  # Signal handlers can only be changed by the main thread.
        yield
        return
    try:
        yield
    finally:
        signal.signal(signal.SIGTERM, previous_handler)


def record_run(
    output: Path,
    topics: Sequence[str],
    all_topics: bool,
    use_sim_time: bool = False,
    duration: float | None = None,
    qos_overrides: Path | None = None,
    storage_config: Path | None = None,
    host_telemetry_interval: float | None = None,
    run_configuration: dict[str, Any] | None = None,
) -> tuple[dict[str, Any], int]:
    """Record a ROS 2 run and leave an immutable run directory plus manifest."""
    topics = _validated_topics(topics)
    if all_topics == bool(topics):
        raise TraceError("Choose exactly one of explicit topics or --all")
    if duration is not None and (not math.isfinite(duration) or duration <= 0):
        raise TraceError("--duration must be a finite number greater than zero")
    if host_telemetry_interval is not None and not 0.1 <= host_telemetry_interval <= 3600:
        raise TraceError("--telemetry-interval must be between 0.1 and 3600 seconds")
    for optional_file, label in (
        (qos_overrides, "QoS overrides"),
        (storage_config, "storage config"),
    ):
        if optional_file is not None and not optional_file.is_file():
            raise TraceError(f"{label} file does not exist: {optional_file}")

    run_dir = output.expanduser().resolve()
    if run_dir.exists():
        raise TraceError(f"Output already exists; refusing to overwrite: {run_dir}")
    run_dir.parent.mkdir(parents=True, exist_ok=True)
    run_dir.mkdir()
    if run_configuration is not None:
        atomic_write_json(run_dir / "run-config.json", run_configuration)
    bag_dir = run_dir / "bag"
    command = build_record_command(
        bag_dir, topics, all_topics, use_sim_time, qos_overrides, storage_config
    )
    started_at = utc_now()
    start_clock = time.monotonic()
    manifest: dict[str, Any] = {
        "schema_version": SCHEMA_VERSION,
        "run_id": run_dir.name,
        "status": "recording",
        "started_at": started_at,
        "finished_at": None,
        "elapsed_seconds": None,
        "stop_reason": None,
        "return_code": None,
        "storage_id": "mcap",
        "bag_path": "bag",
        "host_context": host_context(),
        "host_telemetry": {
            "enabled": host_telemetry_interval is not None,
            "path": "host-telemetry.jsonl" if host_telemetry_interval is not None else None,
            "interval_seconds": host_telemetry_interval,
            "time_source": "host_wall_clock_utc",
        },
        "inference_events_path": "inference-events.jsonl",
        "recording": {
            "topics": topics,
            "all_topics": all_topics,
            "use_sim_time": use_sim_time,
            "requested_duration_seconds": duration,
            "qos_overrides_file": str(qos_overrides.resolve()) if qos_overrides else None,
            "storage_config_file": str(storage_config.resolve()) if storage_config else None,
        },
        "run_context": (
            {
                key: run_configuration.get(key)
                for key in ("robot_id", "experiment_id", "source_revision", "labels", "metadata")
            }
            if run_configuration is not None
            else None
        ),
        "run_config_path": "run-config.json" if run_configuration is not None else None,
        "command": command,
        "artifacts": [],
    }
    manifest_path = run_dir / MANIFEST_NAME
    atomic_write_json(manifest_path, manifest)
    return_code = 1
    stop_reason = "startup_error"
    interrupted = False
    log_path = run_dir / "record.log"
    telemetry_recorder: HostTelemetryRecorder | None = None
    telemetry_summary: dict[str, Any] | None = None

    try:
        if host_telemetry_interval is not None:
            telemetry_recorder = HostTelemetryRecorder(run_dir, host_telemetry_interval)
            telemetry_recorder.start()
        with log_path.open("wb") as log_stream:
            process = subprocess.Popen(
                command,
                stdout=log_stream,
                stderr=subprocess.STDOUT,
                start_new_session=(os.name == "posix"),
            )
            stop_reason = "process_exit"
            try:
                with _handle_sigterm():
                    if duration is None:
                        return_code = process.wait()
                    else:
                        try:
                            return_code = process.wait(timeout=duration)
                        except subprocess.TimeoutExpired:
                            stop_reason = "duration_reached"
                            return_code = _signal_process(process)
            except KeyboardInterrupt:
                interrupted = True
                stop_reason = "user_interrupt"
                return_code = _signal_process(process)
            except _TerminationRequested:
                stop_reason = "termination_signal"
                return_code = _signal_process(process)
    except OSError as exc:
        with log_path.open("a", encoding="utf-8") as log_stream:
            log_stream.write(f"Unable to start ROS 2 recording: {exc}\n")
    finally:
        if telemetry_recorder is not None:
            telemetry_summary = telemetry_recorder.stop()

    elapsed = round(time.monotonic() - start_clock, 3)
    with _run_lock(run_dir):
        artifacts = _artifact_inventory(bag_dir, run_dir)
        bag_ready = any(item["kind"] == "rosbag2_metadata" for item in artifacts) and any(
            item["kind"] == "mcap" for item in artifacts
        )
        requested_stop = interrupted or stop_reason in {"duration_reached", "termination_signal"}
        acceptable_exit = return_code == 0 or (
            requested_stop and return_code in (-signal.SIGINT, 130)
        )
        status = "complete" if bag_ready and acceptable_exit else "failed"
        manifest.update(
            {
                "status": status,
                "finished_at": utc_now(),
                "elapsed_seconds": elapsed,
                "stop_reason": stop_reason,
                "return_code": return_code,
                "artifacts": artifacts,
                "host_telemetry_result": telemetry_summary,
            }
        )
        atomic_write_json(manifest_path, manifest)
    return manifest, (0 if status == "complete" else (return_code or 1))


def append_inference_event(
    run_dir: Path,
    model_id: str,
    latency_ms: float,
    status: str = "success",
    input_timestamp_ns: int | None = None,
) -> dict[str, Any]:
    """Append a low-volume inference event to a currently active run."""
    run_dir = run_dir.expanduser().resolve()
    with _run_lock(run_dir):
        manifest = load_manifest(run_dir)
        if manifest["status"] != "recording":
            raise TraceError("Inference events can only be appended while a run is recording")
        if not isinstance(model_id, str) or not model_id.strip() or len(model_id) > 256:
            raise TraceError("Model ID must contain 1 to 256 characters")
        if isinstance(latency_ms, bool) or not isinstance(latency_ms, (int, float)):
            raise TraceError("Inference latency must be a finite, non-negative number")
        if not math.isfinite(latency_ms) or latency_ms < 0:
            raise TraceError("Inference latency must be a finite, non-negative number")
        if status not in {"success", "failure", "timeout"}:
            raise TraceError("Inference event status must be success, failure, or timeout")
        if input_timestamp_ns is not None and (
            isinstance(input_timestamp_ns, bool)
            or not isinstance(input_timestamp_ns, int)
            or input_timestamp_ns < 0
        ):
            raise TraceError("Input timestamp must be a non-negative integer")

        event_time_ns = time.time_ns()
        event = {
            "schema_version": 1,
            "event_type": "inference",
            "event_time_unix_ns": event_time_ns,
            "event_time_utc": datetime.fromtimestamp(
                event_time_ns / 1_000_000_000, tz=timezone.utc
            ).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
            "monotonic_ns": time.monotonic_ns(),
            "model_id": model_id.strip(),
            "latency_ms": round(latency_ms, 6),
            "status": status,
            "input_timestamp_ns": input_timestamp_ns,
        }
        encoded = (
            json.dumps(event, separators=(",", ":"), sort_keys=True, allow_nan=False) + "\n"
        ).encode()
        event_path = run_dir / "inference-events.jsonl"
        if event_path.is_symlink():
            raise TraceError("Refusing to append to a symlinked inference-event file")
        flags = os.O_WRONLY | os.O_APPEND | os.O_CREAT | getattr(os, "O_NOFOLLOW", 0)
        file_descriptor = os.open(event_path, flags, 0o600)
        try:
            offset = 0
            while offset < len(encoded):
                offset += os.write(file_descriptor, encoded[offset:])
            os.fsync(file_descriptor)
        finally:
            os.close(file_descriptor)
    return event


def resolve_bag_path(path: Path) -> Path:
    """Resolve a run folder or rosbag2 bag folder to its underlying bag URI."""
    path = path.expanduser().resolve()
    if path.is_file() and path.name == MANIFEST_NAME:
        path = path.parent
    if path.is_dir() and (path / MANIFEST_NAME).is_file():
        manifest = load_manifest(path)
        bag_path = (path / manifest["bag_path"]).resolve()
        try:
            bag_path.relative_to(path)
        except ValueError as exc:
            raise TraceError("Manifest bag path points outside the run directory") from exc
        if not bag_path.is_dir():
            raise TraceError(f"Bag directory does not exist: {bag_path}")
        return bag_path
    if path.is_dir() and (path / "metadata.yaml").is_file():
        return path
    raise TraceError(f"Expected a ros2-trace run directory or rosbag2 bag directory: {path}")


def mcap_files(path: Path) -> list[Path]:
    path = path.expanduser().resolve()
    if path.is_file() and path.suffix.lower() == ".mcap":
        return [path]
    bag_dir = resolve_bag_path(path)
    files = sorted(file for file in bag_dir.rglob("*.mcap") if file.is_file())
    if not files:
        raise TraceError(f"No MCAP files found under {bag_dir}")
    return files


def summarize_mcap(path: Path) -> dict[str, Any]:
    """Read topic counts and log-time bounds from MCAP summary data or a scan."""
    try:
        from mcap.reader import make_reader
    except ImportError as exc:  # pragma: no cover - exercised without the optional extra.
        raise TraceError(
            "MCAP summary requires the optional dependency; install ros2-trace[mcap]"
        ) from exc

    file_summaries: list[dict[str, Any]] = []
    for file_path in mcap_files(path):
        topic_counts: dict[str, int] = {}
        topic_types: dict[str, set[str]] = {}
        first_log_time: int | None = None
        last_log_time: int | None = None
        message_count = 0
        try:
            with file_path.open("rb") as stream:
                reader = make_reader(stream, validate_crcs=True)
                summary = reader.get_summary()
                if summary is not None and summary.statistics is not None:
                    statistics = summary.statistics
                    message_count = statistics.message_count
                    first_log_time = statistics.message_start_time if message_count else None
                    last_log_time = statistics.message_end_time if message_count else None
                    for channel_id, channel in summary.channels.items():
                        count = statistics.channel_message_counts.get(channel_id, 0)
                        topic_counts[channel.topic] = topic_counts.get(channel.topic, 0) + count
                        schema = summary.schemas.get(channel.schema_id)
                        if schema is not None and schema.name:
                            topic_types.setdefault(channel.topic, set()).add(schema.name)
                else:
                    for schema, channel, message in reader.iter_messages():
                        message_count += 1
                        topic_counts[channel.topic] = topic_counts.get(channel.topic, 0) + 1
                        if schema is not None and schema.name:
                            topic_types.setdefault(channel.topic, set()).add(schema.name)
                        first_log_time = (
                            message.log_time
                            if first_log_time is None
                            else min(first_log_time, message.log_time)
                        )
                        last_log_time = (
                            message.log_time
                            if last_log_time is None
                            else max(last_log_time, message.log_time)
                        )
        except Exception as exc:
            raise TraceError(f"Cannot summarize MCAP file {file_path}: {exc}") from exc

        file_summaries.append(
            {
                "path": str(file_path),
                "size_bytes": file_path.stat().st_size,
                "message_count": message_count,
                "log_time_start_ns": first_log_time,
                "log_time_end_ns": last_log_time,
                "topics": [
                    {
                        "name": topic,
                        "message_count": count,
                        "message_types": sorted(topic_types.get(topic, set())),
                    }
                    for topic, count in sorted(topic_counts.items())
                ],
            }
        )

    populated_starts = [
        item["log_time_start_ns"]
        for item in file_summaries
        if item["log_time_start_ns"] is not None
    ]
    populated_ends = [
        item["log_time_end_ns"] for item in file_summaries if item["log_time_end_ns"] is not None
    ]
    return {
        "kind": "mcap_summary",
        "source": "mcap_log_time",
        "message_count": sum(item["message_count"] for item in file_summaries),
        "log_time_start_ns": min(populated_starts) if populated_starts else None,
        "log_time_end_ns": max(populated_ends) if populated_ends else None,
        "files": file_summaries,
        "note": (
            "Times are MCAP log times in nanoseconds; they are not sensor header stamps or proof "
            "of clock synchronization."
        ),
    }


def summarize_pointcloud_mcap(path: Path) -> dict[str, Any]:
    """Measure PointCloud2 payload sizes and MCAP log-time gaps without decoding CDR fields."""
    try:
        from mcap.reader import make_reader
    except ImportError as exc:  # pragma: no cover - exercised without the optional extra.
        raise TraceError(
            "PointCloud2 summary requires the optional dependency; install ros2-trace[mcap]"
        ) from exc

    totals: dict[str, dict[str, Any]] = {}
    for file_path in mcap_files(path):
        per_file: dict[str, dict[str, Any]] = {}
        try:
            with file_path.open("rb") as stream:
                reader = make_reader(stream, validate_crcs=True)
                summary = reader.get_summary()
                if summary is None:
                    messages = reader.iter_messages()
                else:
                    point_topics = {
                        channel.topic
                        for channel in summary.channels.values()
                        if (schema := summary.schemas.get(channel.schema_id)) is not None
                        and _is_pointcloud2_schema(schema.name)
                    }
                    if not point_topics:
                        continue
                    messages = reader.iter_messages(topics=point_topics)
                for schema, channel, message in messages:
                    if schema is None or not _is_pointcloud2_schema(schema.name):
                        continue
                    item = per_file.setdefault(
                        channel.topic,
                        {
                            "message_count": 0,
                            "serialized_bytes": 0,
                            "min_message_size_bytes": None,
                            "max_message_size_bytes": 0,
                            "first_log_time_ns": None,
                            "last_log_time_ns": None,
                            "gap_count": 0,
                            "gap_total_ns": 0,
                            "max_gap_ns": 0,
                            "previous_log_time_ns": None,
                            "decoded_message_count": 0,
                            "malformed_message_count": 0,
                            "issue_message_count": 0,
                            "empty_cloud_count": 0,
                            "frame_ids": set(),
                            "frame_ids_truncated": False,
                            "issue_counts": {},
                            "sample_errors": [],
                        },
                    )
                    try:
                        cloud = decode_pointcloud2(message.data)
                        item["decoded_message_count"] += 1
                        if cloud.frame_id:
                            if cloud.frame_id in item["frame_ids"]:
                                pass
                            elif len(item["frame_ids"]) < 32:
                                item["frame_ids"].add(cloud.frame_id)
                            else:
                                item["frame_ids_truncated"] = True
                        if cloud.point_count == 0:
                            item["empty_cloud_count"] += 1
                        if cloud.issues:
                            item["issue_message_count"] += 1
                            for issue in cloud.issues:
                                item["issue_counts"][issue] = item["issue_counts"].get(issue, 0) + 1
                    except ValueError as exc:
                        item["malformed_message_count"] += 1
                        if len(item["sample_errors"]) < 5:
                            item["sample_errors"].append(str(exc))
                    payload_size = len(message.data)
                    item["message_count"] += 1
                    item["serialized_bytes"] += payload_size
                    item["min_message_size_bytes"] = (
                        payload_size
                        if item["min_message_size_bytes"] is None
                        else min(item["min_message_size_bytes"], payload_size)
                    )
                    item["max_message_size_bytes"] = max(
                        item["max_message_size_bytes"], payload_size
                    )
                    if item["first_log_time_ns"] is None:
                        item["first_log_time_ns"] = message.log_time
                    previous = item["previous_log_time_ns"]
                    if previous is not None:
                        gap = message.log_time - previous
                        item["gap_count"] += 1
                        item["gap_total_ns"] += gap
                        item["max_gap_ns"] = max(item["max_gap_ns"], gap)
                    item["previous_log_time_ns"] = message.log_time
                    item["last_log_time_ns"] = message.log_time
        except Exception as exc:
            raise TraceError(f"Cannot inspect PointCloud2 messages in {file_path}: {exc}") from exc

        for topic, sample in per_file.items():
            total = totals.setdefault(
                topic,
                {
                    "message_count": 0,
                    "serialized_bytes": 0,
                    "min_message_size_bytes": None,
                    "max_message_size_bytes": 0,
                    "first_log_time_ns": None,
                    "last_log_time_ns": None,
                    "gap_count": 0,
                    "gap_total_ns": 0,
                    "max_gap_ns": 0,
                    "segment_count": 0,
                    "decoded_message_count": 0,
                    "malformed_message_count": 0,
                    "issue_message_count": 0,
                    "empty_cloud_count": 0,
                    "frame_ids": set(),
                    "frame_ids_truncated": False,
                    "issue_counts": {},
                    "sample_errors": [],
                },
            )
            total["message_count"] += sample["message_count"]
            total["serialized_bytes"] += sample["serialized_bytes"]
            total["min_message_size_bytes"] = (
                sample["min_message_size_bytes"]
                if total["min_message_size_bytes"] is None
                else min(total["min_message_size_bytes"], sample["min_message_size_bytes"])
            )
            total["max_message_size_bytes"] = max(
                total["max_message_size_bytes"], sample["max_message_size_bytes"]
            )
            total["first_log_time_ns"] = min(
                value
                for value in (total["first_log_time_ns"], sample["first_log_time_ns"])
                if value is not None
            )
            total["last_log_time_ns"] = max(
                value
                for value in (total["last_log_time_ns"], sample["last_log_time_ns"])
                if value is not None
            )
            total["gap_count"] += sample["gap_count"]
            total["gap_total_ns"] += sample["gap_total_ns"]
            total["max_gap_ns"] = max(total["max_gap_ns"], sample["max_gap_ns"])
            total["segment_count"] += 1
            for counter in (
                "decoded_message_count",
                "malformed_message_count",
                "issue_message_count",
                "empty_cloud_count",
            ):
                total[counter] += sample[counter]
            for frame_id in sample["frame_ids"]:
                if frame_id in total["frame_ids"]:
                    continue
                if len(total["frame_ids"]) < 32:
                    total["frame_ids"].add(frame_id)
                else:
                    total["frame_ids_truncated"] = True
            total["frame_ids_truncated"] |= sample["frame_ids_truncated"]
            for issue, count in sample["issue_counts"].items():
                total["issue_counts"][issue] = total["issue_counts"].get(issue, 0) + count
            total["sample_errors"].extend(sample["sample_errors"][:5 - len(total["sample_errors"])])

    topics = []
    for topic, item in sorted(totals.items()):
        span = item["last_log_time_ns"] - item["first_log_time_ns"]
        topics.append(
            {
                "name": topic,
                "message_count": item["message_count"],
                "serialized_bytes": item["serialized_bytes"],
                "mean_message_size_bytes": round(
                    item["serialized_bytes"] / item["message_count"], 3
                ),
                "min_message_size_bytes": item["min_message_size_bytes"],
                "max_message_size_bytes": item["max_message_size_bytes"],
                "mcap_log_rate_hz": round(item["message_count"] / (span / 1e9), 3)
                if span > 0
                else None,
                "segment_count": item["segment_count"],
                "intra_segment_gap_count": item["gap_count"],
                "mean_intra_segment_log_time_gap_ns": round(
                    item["gap_total_ns"] / item["gap_count"], 3
                )
                if item["gap_count"]
                else None,
                "max_intra_segment_log_time_gap_ns": item["max_gap_ns"]
                if item["gap_count"]
                else None,
                "pointcloud_validation": {
                    "decoded_message_count": item["decoded_message_count"],
                    "malformed_message_count": item["malformed_message_count"],
                    "issue_message_count": item["issue_message_count"],
                    "empty_cloud_count": item["empty_cloud_count"],
                    "frame_ids": sorted(item["frame_ids"])[:32],
                    "frame_id_count": len(item["frame_ids"]),
                    "frame_ids_truncated": item["frame_ids_truncated"],
                    "issue_counts": dict(sorted(item["issue_counts"].items())),
                    "sample_errors": item["sample_errors"],
                    "geometry_validated": False,
                },
            }
        )
    return {
        "topics": topics,
        "note": (
            "PointCloud2 CDR envelopes, field bounds, frame IDs, empty clouds, "
            "and data/row lengths "
            "are checked. Point values and geometry are not decoded; no TF coverage, sensor-clock "
            "alignment, or task-quality claim is made. Payload sizes and timing use MCAP evidence."
        ),
    }


def _is_pointcloud2_schema(name: str) -> bool:
    normalized = name.strip().casefold().replace("::", "/")
    normalized = normalized.replace("/msg/dds_/", "/").replace("/msg/", "/")
    return normalized.rstrip("_") == "sensor_msgs/pointcloud2"


def replay(path: Path, rate: float = 1.0, loop: bool = False) -> int:
    if not math.isfinite(rate) or rate <= 0:
        raise TraceError("Playback rate must be a finite number greater than zero")
    bag_dir = resolve_bag_path(path)
    if not shutil.which("ros2"):
        raise TraceError("ROS 2 CLI ('ros2') is not on PATH. Source your ROS 2 setup.bash first.")
    command = ["ros2", "bag", "play", str(bag_dir), "--rate", str(rate)]
    if loop:
        command.append("--loop")
    return subprocess.run(command, check=False).returncode


def open_viewer(path: Path) -> int:
    files = mcap_files(path)
    viewer = shutil.which("rerun")
    if not viewer:
        raise TraceError("Rerun is not on PATH. Install it with 'pip install rerun-sdk'.")
    command = [viewer, *(str(file) for file in files)]
    return subprocess.run(command, check=False).returncode


def inspect_run(path: Path) -> dict[str, Any]:
    path = path.expanduser().resolve()
    if path.is_file() and path.suffix.lower() == ".mcap":
        return {
            "kind": "mcap_file",
            "path": str(path),
            "size_bytes": path.stat().st_size,
            "viewer_command": ["rerun", str(path)],
        }
    if path.is_dir() and (path / MANIFEST_NAME).is_file():
        manifest = load_manifest(path)
        manifest["run_directory"] = str(path)
        return manifest
    if path.is_dir() and (path / "metadata.yaml").is_file():
        ros2 = shutil.which("ros2")
        if not ros2:
            raise TraceError("This bag has no ros2-trace manifest and ROS 2 CLI is not on PATH")
        result = subprocess.run(
            [ros2, "bag", "info", str(path)], capture_output=True, check=False, text=True
        )
        if result.returncode:
            raise TraceError(f"ros2 bag info exited with status {result.returncode}")
        return {
            "kind": "rosbag2_directory",
            "path": str(path),
            "rosbag_info": result.stdout.strip(),
        }
    raise TraceError(f"No run manifest, rosbag2 bag, or MCAP file found at {path}")


def validate_run(path: Path, sha256: bool = False) -> dict[str, Any]:
    """Check run artifact presence, path safety, sizes, and optionally file hashes."""
    run_dir = path.expanduser().resolve()
    manifest = load_manifest(run_dir)
    errors: list[str] = []
    warnings: list[str] = []
    if manifest.get("status") != "complete":
        errors.append(f"run status is {manifest.get('status')!r}, not 'complete'")

    bag_path = manifest.get("bag_path")
    if not isinstance(bag_path, str) or not bag_path:
        raise TraceError("Run manifest has an invalid bag_path")
    bag_dir = (run_dir / bag_path).resolve()
    try:
        bag_dir.relative_to(run_dir)
    except ValueError as exc:
        raise TraceError("Manifest bag path points outside the run directory") from exc
    if not bag_dir.is_dir():
        errors.append("bag directory is missing")

    artifacts = manifest.get("artifacts")
    if not isinstance(artifacts, list):
        raise TraceError("Run manifest artifacts must be an array")
    expected_paths: set[str] = set()
    checksums: dict[str, str] = {}
    checked_count = 0
    for artifact in artifacts:
        if not isinstance(artifact, dict) or not isinstance(artifact.get("path"), str):
            errors.append("manifest contains an invalid artifact entry")
            continue
        relative_path = artifact["path"]
        relative = Path(relative_path)
        if relative.is_absolute() or ".." in relative.parts:
            errors.append(f"artifact path is not a safe relative path: {relative_path}")
            continue
        artifact_path = run_dir / relative
        resolved_path = artifact_path.resolve()
        try:
            resolved_path.relative_to(run_dir)
        except ValueError:
            errors.append(f"artifact path escapes run directory: {relative_path}")
            continue
        current_path = run_dir
        path_is_symlink = False
        for component in relative.parts:
            current_path = current_path / component
            if current_path.is_symlink():
                path_is_symlink = True
                break
        if path_is_symlink:
            errors.append(f"artifact is a symlink: {relative_path}")
            continue
        if not resolved_path.is_file():
            errors.append(f"artifact is missing: {relative_path}")
            continue
        expected_paths.add(Path(relative_path).as_posix())
        actual_size = resolved_path.stat().st_size
        if isinstance(artifact.get("size_bytes"), bool) or artifact.get(
            "size_bytes"
        ) != actual_size:
            errors.append(
                f"artifact size changed: {relative_path} "
                f"(manifest {artifact.get('size_bytes')!r}, actual {actual_size})"
            )
        if sha256:
            digest = hashlib.sha256()
            with resolved_path.open("rb") as stream:
                for block in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(block)
            checksums[Path(relative_path).as_posix()] = digest.hexdigest()
        checked_count += 1

    actual_artifacts = _artifact_inventory(bag_dir, run_dir) if bag_dir.is_dir() else []
    actual_paths = {item["path"] for item in actual_artifacts}
    for missing in sorted(expected_paths - actual_paths):
        errors.append(f"artifact is no longer inventoried on disk: {missing}")
    for extra in sorted(actual_paths - expected_paths):
        warnings.append(f"artifact is present but absent from the saved inventory: {extra}")
    if not any(item["kind"] == "rosbag2_metadata" for item in actual_artifacts):
        errors.append("bag metadata.yaml is missing")
    if not any(item["kind"] == "mcap" for item in actual_artifacts):
        errors.append("no MCAP segment is present")

    result: dict[str, Any] = {
        "kind": "run_validation",
        "run_id": manifest.get("run_id"),
        "status": manifest.get("status"),
        "valid": not errors,
        "checked_artifact_count": checked_count,
        "checksum_algorithm": "sha256" if sha256 else None,
        "errors": errors,
        "warnings": warnings,
        "note": (
            "This checks file presence, safe paths, manifest sizes, and optional checksums; "
            "it does not parse MCAP messages or verify topic counts."
        ),
    }
    if sha256:
        result["sha256"] = checksums
    return result


def compare_runs(left_path: Path, right_path: Path) -> dict[str, Any]:
    left_dir = left_path.expanduser().resolve()
    right_dir = right_path.expanduser().resolve()
    left = load_manifest(left_dir)
    right = load_manifest(right_dir)
    left_topics = set(left["recording"].get("topics", []))
    right_topics = set(right["recording"].get("topics", []))
    left_bytes = sum(item.get("size_bytes", 0) for item in left.get("artifacts", []))
    right_bytes = sum(item.get("size_bytes", 0) for item in right.get("artifacts", []))
    return {
        "left": {"run_id": left["run_id"], "status": left["status"]},
        "right": {"run_id": right["run_id"], "status": right["status"]},
        "same_topics": left_topics == right_topics,
        "same_topic_selection_mode": left["recording"].get("all_topics")
        == right["recording"].get("all_topics"),
        "left_only_topics": sorted(left_topics - right_topics),
        "right_only_topics": sorted(right_topics - left_topics),
        "same_storage_id": left.get("storage_id") == right.get("storage_id"),
        "same_sim_time_setting": left["recording"].get("use_sim_time")
        == right["recording"].get("use_sim_time"),
        "left_artifact_bytes": left_bytes,
        "right_artifact_bytes": right_bytes,
        "artifact_size_delta_bytes_right_minus_left": right_bytes - left_bytes,
        "note": (
            "This compares capture metadata and file sizes; it does not compare robot behavior "
            "or sensor values."
        ),
    }


def check_environment() -> dict[str, Any]:
    ros2 = shutil.which("ros2")
    rerun = shutil.which("rerun")
    mcap = shutil.which("mcap")
    report: dict[str, Any] = {
        "ros2_cli": {"available": ros2 is not None, "path": ros2},
        "rerun_viewer": {"available": rerun is not None, "path": rerun},
        "mcap_cli": {"available": mcap is not None, "path": mcap},
        "mcap_storage_plugin": "not probed; install ros-$ROS_DISTRO-rosbag2-storage-mcap",
    }
    if ros2:
        result = subprocess.run(
            [ros2, "bag", "--help"], capture_output=True, text=True, check=False
        )
        report["rosbag2_cli"] = {
            "available": result.returncode == 0,
            "return_code": result.returncode,
            "detail": (result.stdout or result.stderr).splitlines()[:2],
        }
    else:
        report["rosbag2_cli"] = {"available": False, "detail": ["ros2 not found on PATH"]}
    return report
