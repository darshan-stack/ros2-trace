"""Validated, dependency-free JSON run configuration loading."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

from .core import TraceError

_ALLOWED_KEYS = {
    "schema_version",
    "topics",
    "all_topics",
    "use_sim_time",
    "duration_seconds",
    "qos_overrides_file",
    "storage_config_file",
    "labels",
    "robot_id",
    "experiment_id",
    "source_revision",
    "metadata",
}
_OPTIONAL_TEXT_FIELDS = {"robot_id", "experiment_id", "source_revision"}


def load_run_config(path: Path) -> dict[str, Any]:
    """Load and validate a run config, resolving referenced files beside the config."""
    config_path = path.expanduser().resolve()
    try:
        payload = json.loads(config_path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise TraceError(f"Cannot read run config {config_path}: {exc}") from exc
    if not isinstance(payload, dict):
        raise TraceError("Run config must be a JSON object")
    unknown = sorted(payload.keys() - _ALLOWED_KEYS)
    if unknown:
        raise TraceError(f"Unknown run config fields: {', '.join(unknown)}")
    if payload.get("schema_version") != 1 or isinstance(payload.get("schema_version"), bool):
        raise TraceError("Run config schema_version must be 1")

    topics = payload.get("topics", [])
    if not isinstance(topics, list) or any(not isinstance(item, str) for item in topics):
        raise TraceError("Run config topics must be an array of strings")
    topics = list(dict.fromkeys(topic.strip() for topic in topics if topic.strip()))
    all_topics = payload.get("all_topics", False)
    if not isinstance(all_topics, bool):
        raise TraceError("Run config all_topics must be a boolean")
    if all_topics == bool(topics):
        raise TraceError("Run config must choose exactly one of topics or all_topics")

    use_sim_time = payload.get("use_sim_time", False)
    if not isinstance(use_sim_time, bool):
        raise TraceError("Run config use_sim_time must be a boolean")
    duration = payload.get("duration_seconds")
    if duration is not None:
        if isinstance(duration, bool) or not isinstance(duration, (int, float)):
            raise TraceError("Run config duration_seconds must be a positive finite number")
        if not math.isfinite(duration) or duration <= 0:
            raise TraceError("Run config duration_seconds must be a positive finite number")

    normalized: dict[str, Any] = {
        "schema_version": 1,
        "topics": topics,
        "all_topics": all_topics,
        "use_sim_time": use_sim_time,
        "duration_seconds": duration,
    }
    for field in ("qos_overrides_file", "storage_config_file"):
        value = payload.get(field)
        if value is not None:
            if not isinstance(value, str) or not value.strip():
                raise TraceError(f"Run config {field} must be a non-empty path string")
            try:
                referenced_path = Path(value).expanduser()
                if not referenced_path.is_absolute():
                    referenced_path = config_path.parent / referenced_path
                referenced_path = referenced_path.resolve()
            except (OSError, RuntimeError, ValueError) as exc:
                raise TraceError(f"Invalid path in run config {field}: {exc}") from exc
            if not referenced_path.is_file():
                raise TraceError(f"Run config {field} does not exist: {referenced_path}")
            normalized[field] = str(referenced_path)
        else:
            normalized[field] = None

    labels = payload.get("labels", [])
    if not isinstance(labels, list) or any(
        not isinstance(label, str) or not label.strip() or len(label) > 128 for label in labels
    ):
        raise TraceError("Run config labels must be non-empty strings of at most 128 characters")
    normalized["labels"] = list(dict.fromkeys(label.strip() for label in labels))

    for field in _OPTIONAL_TEXT_FIELDS:
        value = payload.get(field)
        if value is not None and (
            not isinstance(value, str) or not value.strip() or len(value) > 256
        ):
            raise TraceError(
                f"Run config {field} must be a non-empty string of at most 256 characters"
            )
        normalized[field] = value.strip() if isinstance(value, str) else None

    metadata = payload.get("metadata", {})
    if not isinstance(metadata, dict) or any(not isinstance(key, str) for key in metadata):
        raise TraceError("Run config metadata must be an object with string keys")
    for key, value in metadata.items():
        if not key.strip() or len(key) > 128:
            raise TraceError("Run config metadata keys must contain 1 to 128 characters")
        if value is not None and not isinstance(value, (str, int, float, bool)):
            raise TraceError("Run config metadata values must be scalar JSON values")
        if isinstance(value, float) and not math.isfinite(value):
            raise TraceError("Run config metadata numbers must be finite")
    normalized["metadata"] = metadata
    return normalized
