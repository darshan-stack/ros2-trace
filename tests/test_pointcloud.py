import struct

import pytest

from ros2_trace.pointcloud import decode_pointcloud2


def _serialize_cloud(
    *, frame_id: str = "lidar_link", width: int = 1, height: int = 1, data: bytes = b"\0" * 12
) -> bytes:
    result = bytearray(b"\x00\x01\x00\x00")

    def align(boundary: int) -> None:
        body_offset = len(result) - 4
        result.extend(b"\0" * ((-body_offset) % boundary))

    def u8(value: int) -> None:
        result.extend(struct.pack("<B", value))

    def u32(value: int) -> None:
        align(4)
        result.extend(struct.pack("<I", value))

    def i32(value: int) -> None:
        align(4)
        result.extend(struct.pack("<i", value))

    def string(value: str) -> None:
        encoded = value.encode("utf-8") + b"\0"
        u32(len(encoded))
        result.extend(encoded)

    i32(0)
    u32(5)
    string(frame_id)
    u32(width)
    u32(height)
    u32(3)
    for name, offset in (("x", 0), ("y", 4), ("z", 8)):
        string(name)
        u32(offset)
        u8(7)
        u32(1)
    u8(0)
    u32(12)
    u32(width * 12)
    u32(len(data))
    result.extend(data)
    u8(1)
    return bytes(result)


def test_decodes_pointcloud_layout_without_unpacking_geometry() -> None:
    result = decode_pointcloud2(_serialize_cloud())
    assert result.frame_id == "lidar_link"
    assert result.fields == ("x", "y", "z")
    assert result.point_count == 1
    assert result.point_step == 12
    assert result.row_step == 12
    assert result.data_bytes == 12
    assert result.issues == ()


def test_reports_empty_cloud_and_missing_frame_as_quality_issues() -> None:
    result = decode_pointcloud2(_serialize_cloud(frame_id="", width=0, height=0, data=b""))
    assert result.point_count == 0
    assert "header frame_id is empty" in result.issues
    assert "cloud contains zero points" in result.issues


@pytest.mark.parametrize("payload", [b"", b"\x00\x01\x00\x00", b"\x00\x03\x00\x00"])
def test_rejects_truncated_or_unknown_cdr_envelope(payload: bytes) -> None:
    with pytest.raises(ValueError):
        decode_pointcloud2(payload)


def test_reports_declared_point_data_shortfall() -> None:
    result = decode_pointcloud2(_serialize_cloud(data=b"\0" * 11))
    assert "data has 11 bytes; row_step * height requires 12" in result.issues


def test_detects_unknown_encapsulation() -> None:
    payload = bytearray(_serialize_cloud())
    payload[1] = 9
    with pytest.raises(ValueError, match="encapsulation"):
        decode_pointcloud2(bytes(payload))


def test_mcap_summary_reports_valid_empty_and_malformed_clouds(tmp_path) -> None:
    from mcap.writer import Writer

    from ros2_trace.core import summarize_pointcloud_mcap

    path = tmp_path / "clouds.mcap"
    writer = Writer(str(path))
    writer.start(profile="ros2", library="ros2-trace-test")
    schema_id = writer.register_schema("sensor_msgs/msg/PointCloud2", "ros2msg", b"schema")
    channel_id = writer.register_channel("/lidar/points", "cdr", schema_id)
    writer.add_message(channel_id, log_time=1, publish_time=1, data=_serialize_cloud())
    writer.add_message(
        channel_id,
        log_time=2,
        publish_time=2,
        data=_serialize_cloud(frame_id="", width=0, height=0, data=b""),
    )
    writer.add_message(channel_id, log_time=3, publish_time=3, data=b"malformed")
    writer.finish()

    result = summarize_pointcloud_mcap(path)["topics"][0]
    evidence = result["pointcloud_validation"]
    assert result["message_count"] == 3
    assert evidence["decoded_message_count"] == 2
    assert evidence["malformed_message_count"] == 1
    assert evidence["empty_cloud_count"] == 1
    assert evidence["frame_ids"] == ["lidar_link"]
    assert evidence["frame_id_count"] == 1
    assert "header frame_id is empty" in evidence["issue_counts"]
    assert evidence["geometry_validated"] is False
