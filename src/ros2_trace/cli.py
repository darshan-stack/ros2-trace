"""Command-line interface for ros2-trace."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from .core import (
    TraceError,
    append_inference_event,
    check_environment,
    compare_runs,
    inspect_run,
    open_viewer,
    read_topics_file,
    record_run,
    replay,
)


def _positive_float(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a number") from exc
    if number <= 0:
        raise argparse.ArgumentTypeError("must be greater than zero")
    return number


def _nonnegative_float(value: str) -> float:
    try:
        number = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("must be a number") from exc
    if number < 0:
        raise argparse.ArgumentTypeError("must be zero or greater")
    return number


def _record_parser(subparsers: argparse._SubParsersAction[argparse.ArgumentParser]) -> None:
    record = subparsers.add_parser("record", help="record topics to a new MCAP run directory")
    record.add_argument(
        "--output", "-o", required=True, type=Path, help="new run directory; never overwritten"
    )
    record.add_argument(
        "--topic", action="append", default=[], help="topic to record; repeat for multiple topics"
    )
    record.add_argument(
        "--topics-file",
        type=Path,
        help="UTF-8 file with one ROS topic per line; # starts a comment",
    )
    record.add_argument(
        "--all", dest="all_topics", action="store_true", help="record every discovered topic"
    )
    record.add_argument(
        "--use-sim-time", action="store_true", help="record using the ROS /clock time source"
    )
    record.add_argument(
        "--duration", type=_positive_float, help="stop after N seconds and flush the bag"
    )
    record.add_argument("--qos-overrides", type=Path, help="rosbag2 QoS override YAML file")
    record.add_argument(
        "--storage-config", type=Path, help="rosbag2 MCAP storage configuration YAML"
    )
    record.add_argument(
        "--host-telemetry",
        action="store_true",
        help="sample Linux CPU, memory, disk, and thermal metrics to a JSONL sidecar",
    )
    record.add_argument(
        "--telemetry-interval",
        type=_positive_float,
        default=1.0,
        help="host telemetry sampling interval in seconds (0.1 to 3600)",
    )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ros2-trace",
        description="Local-first ROS 2 MCAP capture, replay, and run comparison.",
    )
    parser.add_argument("--version", action="version", version="ros2-trace 0.1.0")
    subparsers = parser.add_subparsers(dest="command", required=True)
    _record_parser(subparsers)

    play = subparsers.add_parser(
        "replay", help="replay a run or rosbag2 bag into the active ROS graph"
    )
    play.add_argument("path", type=Path, help="ros2-trace run directory or rosbag2 bag directory")
    play.add_argument("--rate", type=_positive_float, default=1.0, help="playback speed multiplier")
    play.add_argument("--loop", action="store_true", help="repeat playback")

    view = subparsers.add_parser("view", help="open run MCAP files in the Rerun viewer")
    view.add_argument("path", type=Path, help="run directory, rosbag2 bag directory, or .mcap file")

    inspect = subparsers.add_parser("inspect", help="print run metadata or ROS 2 bag information")
    inspect.add_argument(
        "path", type=Path, help="run directory, rosbag2 bag directory, or .mcap file"
    )

    compare = subparsers.add_parser("compare", help="compare two run manifests and artifact sizes")
    compare.add_argument("baseline", type=Path)
    compare.add_argument("candidate", type=Path)

    event = subparsers.add_parser(
        "event", help="append one inference event to an active run (not for per-frame logging)"
    )
    event.add_argument("run", type=Path, help="active ros2-trace run directory")
    event.add_argument("--model", required=True, help="stable model ID or version label")
    event.add_argument("--latency-ms", required=True, type=_nonnegative_float)
    event.add_argument(
        "--input-timestamp-ns", type=int, help="input message timestamp in nanoseconds"
    )
    event.add_argument(
        "--status", choices=["success", "failure", "timeout"], default="success"
    )

    subparsers.add_parser("doctor", help="check ROS 2, rosbag2, MCAP CLI, and Rerun availability")
    return parser


def _record(args: argparse.Namespace) -> int:
    topics = list(args.topic)
    if args.topics_file:
        topics.extend(read_topics_file(args.topics_file.expanduser().resolve()))
    if args.all_topics and (topics or args.topics_file):
        raise TraceError("Use --all or explicit topics, not both")
    if not args.all_topics and not topics:
        raise TraceError("Pass --topic, --topics-file, or --all")
    qos_path = args.qos_overrides.expanduser().resolve() if args.qos_overrides else None
    storage_path = args.storage_config.expanduser().resolve() if args.storage_config else None
    print(
        f"Recording to {args.output.expanduser().resolve()} (Ctrl+C stops and flushes the bag)...",
        flush=True,
    )
    manifest, exit_code = record_run(
        output=args.output,
        topics=topics,
        all_topics=args.all_topics,
        use_sim_time=args.use_sim_time,
        duration=args.duration,
        qos_overrides=qos_path,
        storage_config=storage_path,
        host_telemetry_interval=args.telemetry_interval if args.host_telemetry else None,
    )
    print(f"Run {manifest['run_id']}: {manifest['status']}")
    print(f"Directory: {args.output.expanduser().resolve()}")
    if manifest.get("elapsed_seconds") is not None:
        print(f"Elapsed: {manifest['elapsed_seconds']} s")
    if exit_code:
        print(
            f"Recording failed; inspect {args.output.expanduser().resolve() / 'record.log'}",
            file=sys.stderr,
        )
    else:
        print(f"View: ros2-trace view {args.output.expanduser().resolve()}")
    return exit_code


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.command == "record":
            return _record(args)
        if args.command == "replay":
            return replay(args.path, rate=args.rate, loop=args.loop)
        if args.command == "view":
            return open_viewer(args.path)
        if args.command == "inspect":
            print(json.dumps(inspect_run(args.path), indent=2, sort_keys=True))
            return 0
        if args.command == "compare":
            print(json.dumps(compare_runs(args.baseline, args.candidate), indent=2, sort_keys=True))
            return 0
        if args.command == "event":
            event = append_inference_event(
                args.run,
                model_id=args.model,
                latency_ms=args.latency_ms,
                status=args.status,
                input_timestamp_ns=args.input_timestamp_ns,
            )
            print(json.dumps(event, indent=2, sort_keys=True))
            return 0
        if args.command == "doctor":
            result = check_environment()
            print(json.dumps(result, indent=2, sort_keys=True))
            return (
                0 if result["ros2_cli"]["available"] and result["rosbag2_cli"]["available"] else 1
            )
    except TraceError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    except OSError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    parser.error("unknown command")
    return 2
