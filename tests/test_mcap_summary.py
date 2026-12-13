import json
from pathlib import Path

import pytest
from mcap.writer import CompressionType, Writer

from ros2_trace.cli import main
from ros2_trace.core import TraceError, summarize_mcap


def _write_mcap(path: Path, include_statistics: bool = True) -> None:
    writer = Writer(
        str(path), compression=CompressionType.NONE, use_statistics=include_statistics
    )
    writer.start(profile="ros2", library="ros2-trace-test")
    schema_id = writer.register_schema("example/msg/Value", "ros2msg", b"uint64 value")
    channel_ids = {
        topic: writer.register_channel(topic, "cdr", schema_id)
        for topic in ("/tf", "/odom")
    }
    for topic, log_time, payload in (
        ("/tf", 100, b"a"),
        ("/odom", 150, b"b"),
        ("/tf", 200, b"c"),
    ):
        writer.add_message(
            channel_ids[topic], log_time=log_time, publish_time=log_time, data=payload
        )
    writer.finish()


def test_summarize_mcap_reports_channels_counts_and_log_time(tmp_path: Path) -> None:
    mcap_path = tmp_path / "sample.mcap"
    _write_mcap(mcap_path)

    summary = summarize_mcap(mcap_path)

    assert summary["kind"] == "mcap_summary"
    assert summary["source"] == "mcap_log_time"
    assert summary["message_count"] == 3
    assert summary["log_time_start_ns"] == 100
    assert summary["log_time_end_ns"] == 200
    assert summary["files"][0]["topics"] == [
        {"name": "/odom", "message_count": 1, "message_types": ["example/msg/Value"]},
        {"name": "/tf", "message_count": 2, "message_types": ["example/msg/Value"]},
    ]


def test_summarize_mcap_accepts_run_directory(tmp_path: Path) -> None:
    run_dir = tmp_path / "run"
    bag_dir = run_dir / "bag"
    bag_dir.mkdir(parents=True)
    _write_mcap(bag_dir / "segment.mcap")
    (bag_dir / "metadata.yaml").write_text("rosbag2_bagfile_information: {}\n", encoding="utf-8")
    (run_dir / "run.json").write_text(
        json.dumps(
            {
                "schema_version": 1,
                "run_id": "summary-test",
                "status": "complete",
                "started_at": "2026-12-11T00:00:00Z",
                "recording": {"topics": []},
                "bag_path": "bag",
            }
        ),
        encoding="utf-8",
    )

    summary = summarize_mcap(run_dir)

    assert summary["message_count"] == 3
    assert summary["files"][0]["path"].endswith("bag/segment.mcap")


def test_summarize_mcap_rejects_corrupt_input(tmp_path: Path) -> None:
    mcap_path = tmp_path / "corrupt.mcap"
    mcap_path.write_bytes(b"not an MCAP file")

    with pytest.raises(TraceError, match="Cannot summarize MCAP file"):
        summarize_mcap(mcap_path)


def test_summarize_scans_mcap_without_statistics_record(tmp_path: Path) -> None:
    mcap_path = tmp_path / "no-statistics.mcap"
    _write_mcap(mcap_path, include_statistics=False)

    summary = summarize_mcap(mcap_path)

    assert summary["message_count"] == 3
    assert summary["log_time_start_ns"] == 100
    assert summary["log_time_end_ns"] == 200


def test_summarize_cli_prints_json(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    mcap_path = tmp_path / "cli.mcap"
    _write_mcap(mcap_path)

    assert main(["summarize", str(mcap_path)]) == 0
    assert '"message_count": 3' in capsys.readouterr().out
