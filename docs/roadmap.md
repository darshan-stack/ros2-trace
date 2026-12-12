# Roadmap

The first release favors an end-to-end, testable local workflow over a broad feature list.

## 0.1 — Local capture and replay

- [x] Record selected ROS 2 topics to MCAP with rosbag2.
- [x] Save atomic run metadata and artifact sizes.
- [x] Stop by duration or Ctrl+C with a bounded graceful-flush wait.
- [x] Inspect, replay, and open MCAP in Rerun.
- [x] Compare capture settings and artifact sizes.
- [x] Test CLI paths using fake ros2/rerun executables.
- [x] Record host OS/runtime provenance in the run manifest.
- [x] Optionally sample Linux host CPU, memory, free disk, and thermal zones to JSONL.
- [x] Add a low-volume, append-only inference-event CLI interface with timestamped JSONL output.

## 0.2 — Reproducible run context and data validation

- [x] Add robot identifier, source revision, experiment labels, and operator metadata to run context.
- [x] Add a validated versioned JSON run-config file and schema validation tests.
- [x] Add read-only run artifact validation and opt-in SHA-256 checksums with explicit I/O cost.
- [x] Add optional MCAP summary extraction and topic/message-count reporting; structural validation remains a separate file-level check.

## 0.3 — Physical-AI diagnostics

- Add throttling, device-specific counters, and per-process telemetry with clear platform support.
- Add a Python adapter interface for inference frameworks that calls the low-volume event API without shell-per-event overhead.
- Add synchronized overlays for inference latency, dropped frames, and ROS topic frequency.
- Compare selected task metrics only when the evaluator, input set, and timebase are explicitly declared.

## Local dashboard — initial read-only increment

- [x] Browse, search, and filter existing run folders and inspect their manifest context.
- [x] Show artifact validation separately from optional message-level quality evidence, including zero-message warnings.
- [x] Add on-demand local ROS preflight checks and metadata/count/artifact comparison.
- [ ] Add capture controls only after lifecycle and recovery behavior have dedicated safety review and tests.

The first dashboard is a loopback-only reader, not a remote service. It does not modify or upload runs. MCAP content counts and rates require the optional `mcap` dependency; preflight visibility is a point-in-time observation of the active shell's ROS graph.

## Later research

- A plugin API for middleware and hardware communication adapters, including low-latency transport integration and measured latency/loss tests.
- Hardware-in-the-loop and simulator regression suite.
- Plugin API for non-ROS device telemetry and embedded communication links.
- Optional local UI or dataset curation workflow after the capture contract stabilizes.

Roadmap items are plans, not implemented or validated features. The JSONL sidecars are recorded with timestamps but are not yet overlaid in Rerun. The repository README is the source of truth for current support. ROS 2/MCAP hardware validation is still pending.
