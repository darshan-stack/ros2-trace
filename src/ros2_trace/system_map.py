"""Read-only static ROS configuration inventory and runtime graph parsing."""

from __future__ import annotations

import os
import shutil
import subprocess
import xml.etree.ElementTree as ET
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

MAX_CONFIG_FILES = 5000
MAX_CONFIG_BYTES = 1_000_000
MAX_LIVE_NODES = 80
_SKIPPED_DIRS = {".git", ".venv", "build", "install", "log", "node_modules", "__pycache__"}
_RUNTIME_SECTIONS = {
    "publishers": ("topic", "publisher"),
    "subscribers": ("topic", "subscriber"),
    "service servers": ("service", "server"),
    "service clients": ("service", "client"),
    "action servers": ("action", "server"),
    "action clients": ("action", "client"),
}


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _is_substitution(value: str) -> bool:
    return "{" in value or "}" in value or "$(" in value or "${" in value


def _parse_bt(path: Path, relative: str, text: str) -> dict[str, Any] | None:
    try:
        root = ET.fromstring(text)
    except ET.ParseError:
        return None
    trees = [element for element in root.iter() if _local_name(element.tag) == "BehaviorTree"]
    if not trees:
        return None

    behavior_trees: list[dict[str, Any]] = []
    topics: list[dict[str, Any]] = []
    unresolved: list[dict[str, Any]] = []
    for tree_index, tree in enumerate(trees):
        tree_id = tree.attrib.get("ID") or f"BehaviorTree {tree_index + 1}"
        nodes: list[dict[str, Any]] = []
        for element in tree.iter():
            if element is tree:
                continue
            tag = _local_name(element.tag)
            attributes = {str(k): str(v) for k, v in element.attrib.items()}
            kind = (
                "control"
                if tag
                in {
                    "Sequence",
                    "SequenceWithMemory",
                    "Fallback",
                    "ReactiveSequence",
                    "ReactiveFallback",
                    "PipelineSequence",
                    "RoundRobin",
                    "Parallel",
                    "RecoveryNode",
                    "BehaviorTree",
                    "SubTree",
                }
                else "step"
            )
            node = {
                "tree_id": tree_id,
                "tag": tag,
                "kind": kind,
                "name": attributes.get("name") or tag,
                "attributes": attributes,
            }
            nodes.append(node)
            for attr, value in attributes.items():
                if "topic" not in attr.casefold():
                    continue
                reference = {
                    "file": relative,
                    "tree_id": tree_id,
                    "node": node["name"],
                    "node_type": tag,
                    "field": attr,
                    "value": value,
                }
                if not value.strip() or _is_substitution(value):
                    unresolved.append(reference)
                else:
                    topics.append(reference)
        behavior_trees.append({"tree_id": tree_id, "nodes": nodes})

    return {
        "file": relative,
        "trees": behavior_trees,
        "topics": topics,
        "unresolved_topics": unresolved,
    }


def _rviz_topic_refs(value: Any, location: tuple[str, ...] = ()) -> list[tuple[str, str]]:
    found: list[tuple[str, str]] = []
    if isinstance(value, dict):
        for key, child in value.items():
            key_text = str(key)
            next_location = (*location, key_text)
            if "topic" in key_text.casefold():
                if isinstance(child, dict) and "Value" in child:
                    topic = child.get("Value")
                    if isinstance(topic, str) and topic.strip():
                        found.append((" / ".join(next_location), topic.strip()))
                elif isinstance(child, str) and child.strip():
                    found.append((" / ".join(next_location), child.strip()))
            found.extend(_rviz_topic_refs(child, next_location))
    elif isinstance(value, list):
        for index, child in enumerate(value):
            found.extend(_rviz_topic_refs(child, (*location, str(index))))
    return found


def _parse_rviz(relative: str, text: str) -> tuple[dict[str, Any] | None, str | None]:
    try:
        import yaml  # type: ignore[import-not-found]
    except ImportError:
        return None, "RViz parsing requires PyYAML; install ros2-trace[graph]."
    try:
        document = yaml.safe_load(text)
    except yaml.YAMLError as exc:
        return None, f"Could not parse RViz YAML: {exc}"
    if not isinstance(document, dict):
        return None, "RViz file does not contain a YAML mapping."
    manager = document.get("Visualization Manager", {})
    displays = manager.get("Displays", []) if isinstance(manager, dict) else []
    if not isinstance(displays, list):
        return None, "RViz Visualization Manager Displays field is not a list."
    result_displays: list[dict[str, Any]] = []
    topics: list[dict[str, Any]] = []
    for index, display in enumerate(displays):
        if not isinstance(display, dict):
            continue
        display_name = str(display.get("Name") or f"Display {index + 1}")
        display_class = str(display.get("Class") or "unknown")
        enabled = display.get("Enabled")
        refs = _rviz_topic_refs(display)
        result_displays.append(
            {
                "name": display_name,
                "class": display_class,
                "enabled": enabled if isinstance(enabled, bool) else None,
                "topics": [value for _, value in refs],
            }
        )
        for field, value in refs:
            topics.append(
                {
                    "file": relative,
                    "display": display_name,
                    "display_class": display_class,
                    "enabled": enabled if isinstance(enabled, bool) else None,
                    "field": field,
                    "value": value,
                }
            )
    return (
        {
            "file": relative,
            "fixed_frame": manager.get("Global Options", {}).get("Fixed Frame")
            if isinstance(manager, dict) and isinstance(manager.get("Global Options"), dict)
            else None,
            "displays": result_displays,
            "topics": topics,
        },
        None,
    )


def scan_workspace(workspace: Path | None) -> dict[str, Any]:
    """Inventory BT and RViz source files without following symlinks or changing files."""
    if workspace is None:
        return {
            "workspace": None,
            "files_scanned": 0,
            "behavior_trees": [],
            "rviz_configs": [],
            "topics": {},
            "nodes": [],
            "unresolved_topics": [],
            "warnings": [
                "No source workspace selected. Pass --workspace to include BT/RViz files."
            ],
        }
    workspace = workspace.expanduser().resolve()
    if not workspace.is_dir():
        raise ValueError(f"Workspace root is not a directory: {workspace}")

    bt_files: list[dict[str, Any]] = []
    rviz_files: list[dict[str, Any]] = []
    nodes: list[dict[str, Any]] = []
    unresolved: list[dict[str, Any]] = []
    topic_refs: dict[str, dict[str, list[dict[str, Any]]]] = {}
    warnings: list[str] = []
    candidate_count = 0
    parsed_count = 0
    stop = False
    for directory, dirs, files in os.walk(workspace, followlinks=False):
        current = Path(directory)
        dirs[:] = sorted(
            name for name in dirs if name not in _SKIPPED_DIRS and not (current / name).is_symlink()
        )
        for filename in sorted(files):
            path = current / filename
            suffix = path.suffix.casefold()
            if suffix not in {".xml", ".rviz", ".rviz2"} or path.is_symlink():
                continue
            candidate_count += 1
            if candidate_count > MAX_CONFIG_FILES:
                warnings.append(f"Stopped after {MAX_CONFIG_FILES} configuration files.")
                stop = True
                break
            try:
                if path.stat().st_size > MAX_CONFIG_BYTES:
                    warnings.append(
                        f"Skipped oversized configuration file: {path.relative_to(workspace)}"
                    )
                    continue
                relative = path.relative_to(workspace).as_posix()
                text = path.read_text(encoding="utf-8", errors="replace")
            except OSError as exc:
                warnings.append(f"Could not read {path}: {exc}")
                continue
            if suffix == ".xml":
                parsed = _parse_bt(path, relative, text)
                if not parsed:
                    continue
                parsed_count += 1
                bt_files.append(parsed)
                unresolved.extend(parsed["unresolved_topics"])
                for tree in parsed["trees"]:
                    for node in tree["nodes"]:
                        nodes.append(
                            {
                                "source_kind": "behavior_tree",
                                "file": relative,
                                "tree_id": tree["tree_id"],
                                **node,
                            }
                        )
                for ref in parsed["topics"]:
                    topic_refs.setdefault(ref["value"], {"behavior_tree": [], "rviz": []})[
                        "behavior_tree"
                    ].append(ref)
            else:
                parsed, warning = _parse_rviz(relative, text)
                if warning:
                    if warning not in warnings:
                        warnings.append(warning)
                    continue
                if not parsed:
                    continue
                parsed_count += 1
                rviz_files.append(parsed)
                for display in parsed["displays"]:
                    nodes.append(
                        {
                            "source_kind": "rviz_display",
                            "file": relative,
                            **display,
                        }
                    )
                for ref in parsed["topics"]:
                    topic_refs.setdefault(ref["value"], {"behavior_tree": [], "rviz": []})[
                        "rviz"
                    ].append(ref)
        if stop:
            break

    return {
        "workspace": str(workspace),
        "files_scanned": parsed_count,
        "behavior_trees": bt_files,
        "rviz_configs": rviz_files,
        "topics": topic_refs,
        "nodes": nodes,
        "unresolved_topics": unresolved,
        "warnings": warnings,
    }


def build_system_map(
    workspace: Path | None, run_detail: dict[str, Any] | None = None
) -> dict[str, Any]:
    """Merge literal source references with requested and recorded run-topic evidence."""
    scanned = scan_workspace(workspace)
    inventory: dict[str, dict[str, Any]] = {}
    for name, refs in scanned["topics"].items():
        inventory[name] = {
            "name": name,
            "expected": False,
            "message_count": None,
            "behavior_tree": refs["behavior_tree"],
            "rviz": refs["rviz"],
        }
    selected_run = None
    if run_detail is not None:
        manifest = run_detail.get("manifest", {})
        selected_run = manifest.get("run_id")
        expected = manifest.get("recording", {}).get("topics", [])
        for name in expected:
            item = inventory.setdefault(
                name,
                {
                    "name": name,
                    "expected": False,
                    "message_count": None,
                    "behavior_tree": [],
                    "rviz": [],
                },
            )
            item["expected"] = True
        for topic in run_detail.get("topics", []):
            name = topic["name"]
            item = inventory.setdefault(
                name,
                {
                    "name": name,
                    "expected": False,
                    "message_count": None,
                    "behavior_tree": [],
                    "rviz": [],
                },
            )
            item["message_count"] = topic.get("message_count")
    topics = sorted(inventory.values(), key=lambda item: item["name"].casefold())
    return {
        "workspace": scanned["workspace"],
        "selected_run": selected_run,
        "files_scanned": scanned["files_scanned"],
        "behavior_trees": scanned["behavior_trees"],
        "rviz_configs": scanned["rviz_configs"],
        "topics": topics,
        "nodes": scanned["nodes"],
        "unresolved_topics": scanned["unresolved_topics"],
        "warnings": scanned["warnings"],
    }


def _parse_node_info(node_name: str, output: str) -> dict[str, Any]:
    resources: dict[str, list[dict[str, str]]] = {
        "publishers": [],
        "subscribers": [],
        "service_servers": [],
        "service_clients": [],
        "action_servers": [],
        "action_clients": [],
    }
    section_map = {
        "publishers": "publishers",
        "subscribers": "subscribers",
        "service servers": "service_servers",
        "service clients": "service_clients",
        "action servers": "action_servers",
        "action clients": "action_clients",
    }
    section: str | None = None
    for line in output.splitlines():
        stripped = line.strip()
        lowered = stripped.rstrip(":").casefold()
        if lowered in section_map:
            section = section_map[lowered]
            continue
        if not stripped or stripped.endswith(":"):
            continue
        if section and line[:1].isspace() and stripped.startswith("/"):
            name, separator, message_type = stripped.partition(":")
            resources[section].append(
                {"name": name.strip(), "type": message_type.strip() if separator else ""}
            )
    return {"name": node_name, **resources}


def live_ros_graph() -> dict[str, Any]:
    """Take an on-demand, read-only ROS CLI snapshot with bounded node-info calls."""
    ros2 = shutil.which("ros2")
    if ros2 is None:
        return {"available": False, "nodes": [], "warnings": ["ROS 2 CLI not found in this shell."]}
    try:
        result = subprocess.run(
            [ros2, "node", "list"], capture_output=True, text=True, check=False, timeout=5
        )
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"available": False, "nodes": [], "warnings": [str(exc)]}
    if result.returncode != 0:
        return {
            "available": False,
            "nodes": [],
            "warnings": [
                (result.stderr or result.stdout).strip()[:800] or "ros2 node list failed."
            ],
        }
    names = sorted({line.strip() for line in result.stdout.splitlines() if line.strip()})
    warnings: list[str] = []
    if len(names) > MAX_LIVE_NODES:
        names = names[:MAX_LIVE_NODES]
        warnings.append(f"Only the first {MAX_LIVE_NODES} nodes are inspected.")

    def inspect(name: str) -> dict[str, Any]:
        try:
            info = subprocess.run(
                [ros2, "node", "info", name],
                capture_output=True,
                text=True,
                check=False,
                timeout=4,
            )
            if info.returncode != 0:
                return {"name": name, "error": (info.stderr or info.stdout).strip()[:500]}
            return _parse_node_info(name, info.stdout)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return {"name": name, "error": str(exc)}

    inspected: dict[str, dict[str, Any]] = {}
    with ThreadPoolExecutor(max_workers=8) as pool:
        futures = {pool.submit(inspect, name): name for name in names}
        for future in as_completed(futures):
            item = future.result()
            inspected[item["name"]] = item
    return {
        "available": True,
        "nodes": [inspected[name] for name in names],
        "warnings": warnings,
        "topic_count": len(
            {
                endpoint["name"]
                for node in inspected.values()
                for key in ("publishers", "subscribers")
                for endpoint in node.get(key, [])
            }
        ),
    }
