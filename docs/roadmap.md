# Roadmap

The first release favors an end-to-end, testable local workflow over a broad feature list.

## 0.1 — Local capture and replay

- [x] Record selected ROS 2 topics to MCAP with rosbag2.
- [x] Save atomic run metadata and artifact sizes.
- [x] Stop by duration or Ctrl+C with a bounded graceful-flush wait.
- [x] Inspect, replay, and open MCAP in Rerun.
- [x] Compare capture settings and artifact sizes.
- [x] Test CLI paths using fake ros2/rerun executables.

## 0.2 — Reproducible run context

- Add optional metadata for ROS distribution, RMW, host, robot identifier, git revision, and experiment labels.
- Add a validated run-config file and strict schema migration tests.
- Add MCAP summary extraction and topic/message-count reporting.
- Add bag validation and checksum options, with a clear performance cost.

## 0.3 — Physical-AI diagnostics

- Add opt-in Linux device telemetry (CPU, memory, temperatures, throttling) with sampling intervals and clock provenance.
- Add edge-inference events through a small adapter interface rather than framework-specific coupling.
- Add synchronized overlays for inference latency, dropped frames, and ROS topic frequency.
- Compare selected task metrics only when the evaluator, input set, and timebase are explicitly declared.

## Later research

- Additional middleware and transport adapters, with measured latency and loss tests.
- Hardware-in-the-loop and simulator regression suite.
- Plugin API for non-ROS device telemetry and embedded communication links.
- Optional local UI or dataset curation workflow after the capture contract stabilizes.

Roadmap items are plans, not implemented or validated features. The repository README is the source of truth for current support.
