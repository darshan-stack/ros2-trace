"""Read-only local web dashboard for existing ros2-trace run folders."""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from pathlib import Path
from threading import Lock
from typing import Any
from urllib.parse import parse_qs, urlparse

from .core import (
    TraceError,
    mcap_files,
    resolve_bag_path,
    summarize_mcap,
    summarize_pointcloud_mcap,
    validate_run,
)
from .system_map import build_system_map, live_ros_graph

_SUMMARY_CACHE: dict[Path, tuple[tuple[tuple[str, int, int], ...], dict[str, Any]]] = {}
_SUMMARY_CACHE_LOCK = Lock()


def _json_bytes(payload: Any) -> bytes:
    return json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")


def _discover_runs(root: Path) -> list[dict[str, Any]]:
    """Discover immediate child runs (or root itself), without following symlinks."""
    candidates = [root] if (root / "run.json").is_file() else []
    if not candidates:
        try:
            candidates = [
                item
                for item in root.iterdir()
                if item.is_dir() and not item.is_symlink() and (item / "run.json").is_file()
            ]
        except OSError:
            return []
    runs: list[dict[str, Any]] = []
    for path in candidates:
        if path.is_symlink():
            continue
        try:
            manifest = json.loads((path / "run.json").read_text(encoding="utf-8"))
            if not isinstance(manifest, dict) or not isinstance(manifest.get("run_id"), str):
                continue
            runs.append(
                {
                    "key": "." if path == root else path.relative_to(root).as_posix(),
                    "run_id": manifest["run_id"],
                    "status": manifest.get("status", "unknown"),
                    "started_at": manifest.get("started_at"),
                    "finished_at": manifest.get("finished_at"),
                    "elapsed_seconds": manifest.get("elapsed_seconds"),
                    "host_context": manifest.get("host_context", {}),
                    "topics": manifest.get("recording", {}).get("topics", []),
                    "all_topics": manifest.get("recording", {}).get("all_topics", False),
                    "bag_path": manifest.get("bag_path"),
                    "artifacts": manifest.get("artifacts", []),
                    "_path": path,
                }
            )
        except (OSError, json.JSONDecodeError, AttributeError):
            continue
    runs.sort(key=lambda item: str(item.get("started_at") or ""), reverse=True)
    return runs


def _safe_run_path(root: Path, key: str) -> Path:
    if not key or Path(key).is_absolute() or ".." in Path(key).parts:
        raise TraceError("Invalid run path")
    candidate = root / key
    current = root
    for component in Path(key).parts:
        current = current / component
        if current.is_symlink():
            raise TraceError("Run path contains a symlink")
    path = candidate.resolve()
    try:
        path.relative_to(root)
    except ValueError as exc:
        raise TraceError("Run path is outside the configured root") from exc
    if path.is_symlink() or not (path / "run.json").is_file():
        raise TraceError("Run manifest not found")
    return path


class ViewerUnavailableError(TraceError):
    """Raised when the optional Rerun viewer is not installed."""


def _launch_rerun(run_path: Path) -> dict[str, int]:
    viewer = shutil.which("rerun")
    if viewer is None:
        raise ViewerUnavailableError(
            "Rerun is not on PATH. Install it with 'python -m pip install rerun-sdk'."
        )
    files_to_open = mcap_files(run_path)
    resolved_run = run_path.resolve()
    for file_path in files_to_open:
        if file_path.is_symlink():
            raise TraceError(f"MCAP segment is a symlink: {file_path.name}")
        try:
            file_path.resolve().relative_to(resolved_run)
        except ValueError as exc:
            raise TraceError("MCAP segment resolves outside the selected run") from exc
    try:
        process = subprocess.Popen(
            [viewer, *(str(path) for path in files_to_open)],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            close_fds=True,
        )
    except OSError as exc:
        raise TraceError(f"Could not start Rerun: {exc}") from exc
    return {"pid": process.pid, "mcap_files": len(files_to_open)}


def _checked_summary(run_path: Path) -> dict[str, Any]:
    bag_dir = resolve_bag_path(run_path)
    for segment in bag_dir.rglob("*.mcap"):
        if segment.is_symlink():
            raise TraceError(f"MCAP segment is a symlink: {segment.name}")
        try:
            segment.resolve().relative_to(run_path)
        except ValueError as exc:
            raise TraceError("MCAP segment resolves outside the run directory") from exc
    return summarize_mcap(run_path)


def _list_summary(run_path: Path) -> dict[str, Any]:
    """Get list-page counts, caching against manifest/segment sizes and mtimes."""
    try:
        manifest = json.loads((run_path / "run.json").read_text(encoding="utf-8"))
        if manifest.get("status") == "recording":
            return {
                "summary_available": False,
                "summary_error": "Run is still recording; refresh after it stops.",
            }
        bag_dir = resolve_bag_path(run_path)
        files_to_check = [run_path / "run.json", *sorted(bag_dir.rglob("*.mcap"))]
        fingerprint = tuple(
            (path.relative_to(run_path).as_posix(), path.stat().st_size, path.stat().st_mtime_ns)
            for path in files_to_check
            if path.is_file()
        )
    except (TraceError, OSError, ValueError) as exc:
        return {"summary_available": False, "summary_error": str(exc)}
    with _SUMMARY_CACHE_LOCK:
        cached = _SUMMARY_CACHE.get(run_path)
        if cached and cached[0] == fingerprint:
            return cached[1]
    try:
        summary = _checked_summary(run_path)
        counts: dict[str, int] = {}
        for file_summary in summary.get("files", []):
            for topic in file_summary.get("topics", []):
                name = topic["name"]
                counts[name] = counts.get(name, 0) + topic["message_count"]
        span = (
            summary["log_time_end_ns"] - summary["log_time_start_ns"]
            if summary.get("log_time_start_ns") is not None
            and summary.get("log_time_end_ns") is not None
            else None
        )
        result = {
            "summary_available": True,
            "message_count": summary["message_count"],
            "topic_count": len(counts),
            "topic_counts": counts,
            "rates_hz": {
                name: round(count / (span / 1e9), 3) if span and span > 0 else None
                for name, count in counts.items()
            },
            "summary_error": None,
        }
    except (TraceError, OSError) as exc:
        result = {"summary_available": False, "summary_error": str(exc)}
    with _SUMMARY_CACHE_LOCK:
        _SUMMARY_CACHE[run_path] = (fingerprint, result)
        if len(_SUMMARY_CACHE) > 128:
            _SUMMARY_CACHE.pop(next(iter(_SUMMARY_CACHE)))
    return result


def _run_detail(run_path: Path) -> dict[str, Any]:
    manifest = json.loads((run_path / "run.json").read_text(encoding="utf-8"))
    validation = validate_run(run_path)
    summary: dict[str, Any] | None = None
    summary_error: str | None = None
    if manifest.get("status") == "recording":
        summary_error = "Run is still recording; refresh after it stops."
    else:
        try:
            summary = _checked_summary(run_path)
        except (TraceError, OSError) as exc:
            summary_error = str(exc)

    expected = manifest.get("recording", {}).get("topics", [])
    observed: dict[str, int] = {}
    observed_types: dict[str, set[str]] = {}
    if summary:
        combined: dict[str, int] = {}
        for file_summary in summary.get("files", []):
            for topic in file_summary.get("topics", []):
                combined[topic["name"]] = combined.get(topic["name"], 0) + topic["message_count"]
                observed_types.setdefault(topic["name"], set()).update(
                    message_type
                    for message_type in topic.get("message_types", [])
                    if isinstance(message_type, str)
                )
        observed = combined
    quality: list[dict[str, str]] = []
    if manifest.get("status") != "complete":
        quality.append(
            {
                "level": "error",
                "text": (
                    f"Recording status is {manifest.get('status')!r}; "
                    "this run did not finalize cleanly."
                ),
            }
        )
    elif not validation["valid"]:
        quality.append(
            {"level": "error", "text": "The artifact structure does not pass validation."}
        )
    else:
        quality.append(
            {
                "level": "ok",
                "text": "Manifest status and inventoried files pass structural validation.",
            }
        )
    if summary is not None:
        if summary.get("message_count", 0) == 0:
            quality.append(
                {
                    "level": "warning",
                    "text": (
                        "The bag is finalized but contains zero messages; "
                        "it may not be useful data."
                    ),
                }
            )
        for topic in expected:
            if observed.get(topic, 0) == 0:
                quality.append(
                    {
                        "level": "warning",
                        "text": f"Expected topic {topic} has zero observed messages.",
                    }
                )
        if observed and expected and set(observed) - set(expected):
            quality.append(
                {
                    "level": "info",
                    "text": "The bag contains topics not listed in the requested topic selection.",
                }
            )
    elif summary_error:
        quality.append(
            {
                "level": "unavailable",
                "text": f"Message-level quality is unavailable: {summary_error}",
            }
        )
    duration = (
        summary.get("log_time_end_ns") - summary.get("log_time_start_ns")
        if summary
        and summary.get("log_time_start_ns") is not None
        and summary.get("log_time_end_ns") is not None
        else None
    )
    topic_rows = []
    for topic in sorted(set(expected) | set(observed)):
        count = observed.get(topic)
        if summary is not None and topic in expected and count is None:
            count = 0
        topic_rows.append(
            {
                "name": topic,
                "expected": topic in expected,
                "message_count": count,
                "message_types": sorted(observed_types.get(topic, set())),
                "point_cloud": any(
                    _is_point_cloud2_type(message_type)
                    for message_type in observed_types.get(topic, set())
                ),
                "rate_hz": round(count / (duration / 1e9), 3)
                if count is not None and duration and duration > 0
                else None,
            }
        )

    log_tail = ""
    log_path = run_path / "record.log"
    if log_path.is_file():
        try:
            with log_path.open(encoding="utf-8", errors="replace") as stream:
                log_tail = "".join(deque(stream, maxlen=120))
        except OSError:
            pass
    telemetry: list[dict[str, Any]] = []
    telemetry_path = run_path / "host-telemetry.jsonl"
    if telemetry_path.is_file():
        try:
            with telemetry_path.open(encoding="utf-8", errors="replace") as stream:
                lines = deque(stream, maxlen=200)
            for line in lines:
                if line.strip():
                    try:
                        telemetry.append(json.loads(line))
                    except json.JSONDecodeError:
                        continue
        except OSError:
            telemetry = []
    return {
        "manifest": manifest,
        "validation": validation,
        "summary": summary,
        "summary_error": summary_error,
        "quality": quality,
        "topics": topic_rows,
        "log_tail": log_tail,
        "telemetry": telemetry,
        "run_directory": str(run_path),
        "viewer_command": f"ros2-trace view {run_path}",
    }


def _is_point_cloud2_type(message_type: str) -> bool:
    normalized = message_type.strip().casefold().replace("::", "/")
    normalized = normalized.replace("/msg/dds_/", "/").replace("/msg/", "/")
    return normalized.rstrip("_") == "sensor_msgs/pointcloud2"


def _lidar_run_evidence(detail: dict[str, Any]) -> dict[str, Any]:
    cloud_topics = [topic for topic in detail.get("topics", []) if topic.get("point_cloud")]
    topic_rows = {topic["name"]: topic for topic in detail.get("topics", [])}
    tf_topics = sorted(
        name
        for name in ("/tf", "/tf_static")
        if topic_rows.get(name, {}).get("message_count", 0) > 0
    )
    if not cloud_topics:
        return {
            "available": True,
            "topics": [],
            "tf_topics": tf_topics,
            "tf_available": bool(tf_topics),
            "error": None,
        }
    try:
        result = summarize_pointcloud_mcap(Path(detail["run_directory"]))
    except (TraceError, OSError) as exc:
        return {
            "available": False,
            "topics": [],
            "tf_topics": tf_topics,
            "tf_available": bool(tf_topics),
            "error": str(exc),
        }
    expected_names = {topic["name"] for topic in cloud_topics}
    return {
        "available": True,
        "topics": [topic for topic in result["topics"] if topic["name"] in expected_names],
        "tf_topics": tf_topics,
        "tf_available": bool(tf_topics),
        "note": result["note"],
        "error": None,
    }


def _lidar_comparison(left_detail: dict[str, Any], right_detail: dict[str, Any]) -> dict[str, Any]:
    left = _lidar_run_evidence(left_detail)
    right = _lidar_run_evidence(right_detail)
    left_topics = {topic["name"]: topic for topic in left["topics"]}
    right_topics = {topic["name"]: topic for topic in right["topics"]}
    metrics = (
        "message_count",
        "mean_message_size_bytes",
        "max_message_size_bytes",
        "mcap_log_rate_hz",
        "mean_intra_segment_log_time_gap_ns",
        "max_intra_segment_log_time_gap_ns",
    )
    topic_comparisons = []
    for name in sorted(set(left_topics) | set(right_topics)):
        left_topic, right_topic = left_topics.get(name), right_topics.get(name)
        values = {}
        for metric in metrics:
            left_value = left_topic.get(metric) if left_topic else None
            right_value = right_topic.get(metric) if right_topic else None
            values[metric] = {
                "left": left_value,
                "right": right_value,
                "delta_right_minus_left": right_value - left_value
                if left_value is not None and right_value is not None
                else None,
            }
        topic_comparisons.append(
            {
                "name": name,
                "metrics": values,
                "validation": {
                    "left": left_topic.get("pointcloud_validation") if left_topic else None,
                    "right": right_topic.get("pointcloud_validation") if right_topic else None,
                },
            }
        )
    notes = sorted(
        {evidence.get("note") for evidence in (left, right) if evidence.get("note")}
    )
    return {
        "left": left,
        "right": right,
        "topics": topic_comparisons,
        "tf_available": {"left": left["tf_available"], "right": right["tf_available"]},
        "tf_topics": {"left": left["tf_topics"], "right": right["tf_topics"]},
        "note": " ".join(notes),
    }


def _preflight(requested_topics: list[str]) -> dict[str, Any]:
    ros2 = shutil.which("ros2")
    info: dict[str, Any] = {
        "ros_distro": os.environ.get("ROS_DISTRO"),
        "rmw_implementation": os.environ.get("RMW_IMPLEMENTATION"),
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "ros2_cli": {"available": ros2 is not None, "path": ros2},
        "rerun_viewer": {"available": shutil.which("rerun") is not None},
        "mcap_python": False,
        "mcap_storage_plugin": {"available": None, "note": "Not probed"},
        "topics": [],
        "topic_error": None,
        "disk": None,
        "warnings": [],
    }
    try:
        import mcap.reader  # noqa: F401

        info["mcap_python"] = True
    except ImportError:
        info["warnings"].append("Install ros2-trace[mcap] to inspect message counts and rates.")
    if ros2:
        try:
            proc = subprocess.run(
                [ros2, "topic", "list", "-t"],
                capture_output=True,
                text=True,
                check=False,
                timeout=5,
            )
            if proc.returncode == 0:
                info["topics"] = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
            else:
                info["topic_error"] = (proc.stderr or proc.stdout).strip()[:800]
        except (OSError, subprocess.TimeoutExpired) as exc:
            info["topic_error"] = str(exc)
        try:
            proc = subprocess.run(
                [ros2, "pkg", "prefix", "rosbag2_storage_mcap"],
                capture_output=True,
                text=True,
                check=False,
                timeout=5,
            )
            info["mcap_storage_plugin"] = {
                "available": proc.returncode == 0,
                "path": proc.stdout.strip() if proc.returncode == 0 else None,
                "note": "Checked with ros2 pkg prefix; no recording was started.",
            }
        except (OSError, subprocess.TimeoutExpired) as exc:
            info["mcap_storage_plugin"] = {"available": False, "note": str(exc)}
    else:
        info["warnings"].append(
            "ROS 2 CLI is not available in this shell; source the ROS setup "
            "before launching the dashboard."
        )
    if requested_topics:
        visible_names = {line.split(" [", 1)[0] for line in info["topics"]}
        for topic in requested_topics:
            if topic not in visible_names:
                info["warnings"].append(
                    f"Requested topic {topic} is not currently visible in the active ROS graph."
                )
    return info


def serve_dashboard(
    root: Path,
    port: int = 8765,
    open_browser: bool = False,
    workspace: Path | None = None,
) -> None:
    """Serve the read-only dashboard on IPv4 loopback only."""
    root = root.expanduser().resolve()
    if not root.is_dir():
        raise TraceError(f"Run folder root does not exist or is not a directory: {root}")
    workspace = workspace.expanduser().resolve() if workspace else None
    if workspace is not None and not workspace.is_dir():
        raise TraceError(f"Workspace root does not exist or is not a directory: {workspace}")
    page = files("ros2_trace").joinpath("dashboard.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        server_version = "ros2-trace-dashboard"

        def _send(self, status: int, body: bytes, content_type: str) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _is_loopback_host(self) -> bool:
            host = self.headers.get("Host", "").rsplit(":", 1)[0].strip("[]").lower()
            return host in {"127.0.0.1", "localhost"}

        def do_GET(self) -> None:  # noqa: N802
            if not self._is_loopback_host():
                self._send(
                    403,
                    _json_bytes({"error": "Loopback Host header required"}),
                    "application/json; charset=utf-8",
                )
                return
            parsed = urlparse(self.path)
            query = parse_qs(parsed.query)
            try:
                if parsed.path == "/":
                    self._send(200, page, "text/html; charset=utf-8")
                elif parsed.path == "/api/runs":
                    runs = _discover_runs(root)
                    q = query.get("q", [""])[0].casefold()
                    status = query.get("status", [""])[0]
                    selected = [
                        run
                        for run in runs
                        if (not q or q in json.dumps(run, default=str).casefold())
                        and (not status or run["status"] == status)
                    ]
                    for run in selected:
                        run_path = run.pop("_path")
                        run.pop("_path", None)
                        run["artifact_bytes"] = sum(
                            a.get("size_bytes", 0) for a in run["artifacts"] if isinstance(a, dict)
                        )
                        run.update(_list_summary(run_path))
                    self._send(
                        200,
                        _json_bytes({"root": str(root), "runs": selected}),
                        "application/json; charset=utf-8",
                    )
                elif parsed.path == "/api/run":
                    run_path = _safe_run_path(root, query.get("key", [""])[0])
                    self._send(
                        200, _json_bytes(_run_detail(run_path)), "application/json; charset=utf-8"
                    )
                elif parsed.path == "/api/system-map":
                    run_key = query.get("key", [""])[0]
                    detail = _run_detail(_safe_run_path(root, run_key)) if run_key else None
                    self._send(
                        200,
                        _json_bytes(build_system_map(workspace, detail)),
                        "application/json; charset=utf-8",
                    )
                elif parsed.path == "/api/graph/live":
                    self._send(
                        200, _json_bytes(live_ros_graph()), "application/json; charset=utf-8"
                    )
                elif parsed.path == "/api/preflight":
                    requested = [
                        topic.strip()
                        for topic in query.get("topics", [""])[0].split(",")
                        if topic.strip()
                    ]
                    disk = shutil.disk_usage(root)
                    payload = _preflight(requested)
                    payload["disk"] = {
                        "free_bytes": disk.free,
                        "total_bytes": disk.total,
                        "used_bytes": disk.used,
                    }
                    self._send(200, _json_bytes(payload), "application/json; charset=utf-8")
                elif parsed.path == "/api/compare":
                    left_path = _safe_run_path(root, query.get("left", [""])[0])
                    right_path = _safe_run_path(root, query.get("right", [""])[0])
                    left, right = _run_detail(left_path), _run_detail(right_path)
                    lm, rm = left["manifest"], right["manifest"]
                    lidar_comparison = _lidar_comparison(left, right)
                    lt = {
                        item["name"]: item["message_count"]
                        for item in left["topics"]
                        if item["message_count"] is not None
                    }
                    rt = {
                        item["name"]: item["message_count"]
                        for item in right["topics"]
                        if item["message_count"] is not None
                    }
                    left_rates = {
                        item["name"]: item["rate_hz"]
                        for item in left["topics"]
                        if item["rate_hz"] is not None
                    }
                    right_rates = {
                        item["name"]: item["rate_hz"]
                        for item in right["topics"]
                        if item["rate_hz"] is not None
                    }
                    counts_available = left["summary"] is not None and right["summary"] is not None
                    settings = [
                        "all_topics",
                        "use_sim_time",
                        "requested_duration_seconds",
                        "qos_overrides_file",
                        "storage_config_file",
                    ]
                    left_rec, right_rec = lm.get("recording", {}), rm.get("recording", {})
                    payload = {
                        "left": {"run_id": lm["run_id"], "key": query.get("left", [""])[0]},
                        "right": {"run_id": rm["run_id"], "key": query.get("right", [""])[0]},
                        "left_topics": lt,
                        "right_topics": rt,
                        "counts_available": counts_available,
                        "rates_hz": {"left": left_rates, "right": right_rates},
                        "time_bounds_ns": {
                            "left": {
                                "start": left["summary"].get("log_time_start_ns")
                                if left["summary"]
                                else None,
                                "end": left["summary"].get("log_time_end_ns")
                                if left["summary"]
                                else None,
                            },
                            "right": {
                                "start": right["summary"].get("log_time_start_ns")
                                if right["summary"]
                                else None,
                                "end": right["summary"].get("log_time_end_ns")
                                if right["summary"]
                                else None,
                            },
                        },
                        "missing_from_right": sorted(set(lt) - set(rt)),
                        "added_in_right": sorted(set(rt) - set(lt)),
                        "counts": {
                            topic: {
                                "left": lt.get(topic),
                                "right": rt.get(topic),
                                "delta": (rt[topic] - lt[topic])
                                if topic in lt and topic in rt
                                else None,
                                "left_rate_hz": left_rates.get(topic),
                                "right_rate_hz": right_rates.get(topic),
                            }
                            for topic in sorted(set(lt) | set(rt))
                        },
                        "lidar_comparison": lidar_comparison,
                        "settings": [
                            {
                                "name": key,
                                "left": left_rec.get(key),
                                "right": right_rec.get(key),
                                "same": left_rec.get(key) == right_rec.get(key),
                            }
                            for key in settings
                        ],
                        "artifact_bytes": {
                            "left": sum(a.get("size_bytes", 0) for a in lm.get("artifacts", [])),
                            "right": sum(a.get("size_bytes", 0) for a in rm.get("artifacts", [])),
                        },
                        "note": (
                            "Comparison is based on metadata, MCAP counts and file sizes. "
                            "It does not measure sensor-value or robot-behavior equivalence."
                        ),
                    }
                    self._send(200, _json_bytes(payload), "application/json; charset=utf-8")
                else:
                    self._send(
                        404, _json_bytes({"error": "Not found"}), "application/json; charset=utf-8"
                    )
            except (TraceError, OSError, ValueError, json.JSONDecodeError) as exc:
                self._send(400, _json_bytes({"error": str(exc)}), "application/json; charset=utf-8")

        def do_POST(self) -> None:  # noqa: N802
            if not self._is_loopback_host():
                self._send(
                    403,
                    _json_bytes({"error": "Loopback Host header required"}),
                    "application/json; charset=utf-8",
                )
                return
            host_header = self.headers.get("Host", "")
            origin = urlparse(self.headers.get("Origin", ""))
            if origin.scheme != "http" or origin.netloc.casefold() != host_header.casefold():
                self._send(
                    403,
                    _json_bytes({"error": "Same-origin dashboard request required"}),
                    "application/json; charset=utf-8",
                )
                return
            if urlparse(self.path).path != "/api/viewer":
                self._send(
                    404, _json_bytes({"error": "Not found"}), "application/json; charset=utf-8"
                )
                return
            content_type = self.headers.get("Content-Type", "").split(";", 1)[0].strip().casefold()
            if content_type != "application/json":
                self._send(
                    415,
                    _json_bytes({"error": "JSON request body required"}),
                    "application/json; charset=utf-8",
                )
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if length <= 0 or length > 2048:
                    self._send(
                        413,
                        _json_bytes({"error": "Request body must be 1–2048 bytes"}),
                        "application/json; charset=utf-8",
                    )
                    return
                payload = json.loads(self.rfile.read(length))
                key = payload.get("key") if isinstance(payload, dict) else None
                if not isinstance(key, str) or len(key) > 512:
                    raise ValueError("A valid selected-run key is required")
                run_path = _safe_run_path(root, key)
                result = _launch_rerun(run_path)
                self._send(202, _json_bytes(result), "application/json; charset=utf-8")
            except ViewerUnavailableError as exc:
                self._send(503, _json_bytes({"error": str(exc)}), "application/json; charset=utf-8")
            except (TraceError, OSError, ValueError, json.JSONDecodeError) as exc:
                self._send(400, _json_bytes({"error": str(exc)}), "application/json; charset=utf-8")

        def log_message(self, fmt: str, *args: Any) -> None:
            print(f"[dashboard] {self.address_string()} {fmt % args}")

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    print(
        f"ros2-trace dashboard: http://127.0.0.1:{server.server_port} (read-only; runs: {root})",
        flush=True,
    )
    if open_browser:
        webbrowser.open(f"http://127.0.0.1:{server.server_port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nDashboard stopped.", flush=True)
    finally:
        server.server_close()
