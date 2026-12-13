"""Bounded structural decoding helpers for serialized sensor_msgs/PointCloud2 messages.

This validates the standard ROS 2 CDR envelope and point layout. It deliberately does not
interpret point values, transform geometry, or establish sensor/task quality.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass


@dataclass(frozen=True)
class PointCloudEvidence:
    """Safe metadata extracted from one serialized PointCloud2 message."""

    width: int
    height: int
    point_step: int
    row_step: int
    data_bytes: int
    frame_id: str
    fields: tuple[str, ...]
    issues: tuple[str, ...]

    @property
    def point_count(self) -> int:
        return self.width * self.height


def decode_pointcloud2(data: bytes) -> PointCloudEvidence:
    """Decode PointCloud2 metadata and check field/data bounds, raising ValueError if malformed."""
    if len(data) < 4:
        raise ValueError("CDR encapsulation header is truncated")
    encapsulation = data[:2]
    if encapsulation == b"\x00\x00":
        endian = ">"
    elif encapsulation == b"\x00\x01":
        endian = "<"
    else:
        raise ValueError(f"unsupported CDR encapsulation identifier {encapsulation.hex()}")

    cursor = _CdrCursor(data, endian)
    cursor.position = 4
    cursor.read_i32()  # Header.stamp.sec
    nanosec = cursor.read_u32()
    frame_id = cursor.read_string()
    width = cursor.read_u32()
    height = cursor.read_u32()
    field_count = cursor.read_u32()
    if field_count > 4096:
        raise ValueError("PointCloud2 declares an unreasonable number of fields")

    fields: list[tuple[str, int, int, int]] = []
    for _ in range(field_count):
        name = cursor.read_string()
        offset = cursor.read_u32()
        datatype = cursor.read_u8()
        count = cursor.read_u32()
        fields.append((name, offset, datatype, count))

    is_bigendian = cursor.read_u8()
    point_step = cursor.read_u32()
    row_step = cursor.read_u32()
    data_length = cursor.read_u32()
    # Do not copy or unpack the potentially large cloud byte array.
    cloud_data_start = cursor.position
    if data_length > len(data) - cloud_data_start:
        raise ValueError(
            f"PointCloud2 data declares {data_length} bytes but only "
            f"{len(data) - cloud_data_start} remain"
        )
    cursor.position += data_length
    is_dense = cursor.read_u8()
    if cursor.position > len(data):
        raise ValueError("PointCloud2 payload is truncated")

    issues: list[str] = []
    if nanosec >= 1_000_000_000:
        issues.append("header timestamp nanoseconds are outside [0, 1e9)")
    if not frame_id.strip():
        issues.append("header frame_id is empty")
    if is_bigendian not in (0, 1):
        issues.append("is_bigendian is not a boolean value")
    if is_dense not in (0, 1):
        issues.append("is_dense is not a boolean value")
    if width * height > 0 and point_step == 0:
        issues.append("non-empty cloud has point_step=0")
    if row_step < width * point_step:
        issues.append("row_step is smaller than width * point_step")
    required_data = row_step * height
    if data_length < required_data:
        issues.append(
            f"data has {data_length} bytes; row_step * height requires {required_data}"
        )
    if width * height == 0:
        issues.append("cloud contains zero points")

    type_sizes = {1: 1, 2: 1, 3: 2, 4: 2, 5: 4, 6: 4, 7: 4, 8: 8}
    seen: set[str] = set()
    for name, offset, datatype, count in fields:
        if not name:
            issues.append("point field has an empty name")
        if name in seen:
            issues.append(f"duplicate point field {name!r}")
        seen.add(name)
        size = type_sizes.get(datatype)
        if size is None:
            issues.append(f"field {name!r} has unsupported datatype {datatype}")
        elif count == 0 or offset + size * count > point_step:
            issues.append(f"field {name!r} extends beyond point_step")
    if not {"x", "y", "z"}.issubset(seen):
        issues.append("one or more conventional x/y/z fields are absent")

    return PointCloudEvidence(
        width=width,
        height=height,
        point_step=point_step,
        row_step=row_step,
        data_bytes=data_length,
        frame_id=frame_id,
        fields=tuple(name for name, *_ in fields),
        issues=tuple(issues),
    )


class _CdrCursor:
    def __init__(self, data: bytes, endian: str) -> None:
        self.data = data
        self.endian = endian
        self.position = 4

    def _align(self, boundary: int) -> None:
        # CDR alignment is relative to the serialized body after its 4-byte encapsulation.
        relative = self.position - 4
        self.position += (-relative) % boundary

    def _read(self, fmt: str, boundary: int) -> int:
        self._align(boundary)
        size = struct.calcsize(fmt)
        if self.position + size > len(self.data):
            raise ValueError("PointCloud2 CDR payload is truncated")
        value = struct.unpack_from(self.endian + fmt, self.data, self.position)[0]
        self.position += size
        return value

    def read_u8(self) -> int:
        return self._read("B", 1)

    def read_u32(self) -> int:
        return self._read("I", 4)

    def read_i32(self) -> int:
        return self._read("i", 4)

    def read_string(self) -> str:
        length = self.read_u32()
        if length == 0:
            return ""
        if length > len(self.data) - self.position:
            raise ValueError("PointCloud2 CDR string length exceeds payload")
        raw = self.data[self.position : self.position + length]
        self.position += length
        if raw[-1:] != b"\x00":
            raise ValueError("PointCloud2 CDR string is not null terminated")
        try:
            return raw[:-1].decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ValueError("PointCloud2 CDR string is not valid UTF-8") from exc
