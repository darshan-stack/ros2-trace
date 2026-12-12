# Changelog

## Unreleased

- Gracefully finalize recording runs after SIGTERM and preserve the termination reason.
- Add versioned JSON run configs with saved settings and optional experiment provenance.
- Add read-only artifact validation with opt-in SHA-256 checksums.
- Add optional MCAP topic/message-count/log-time summaries through the `mcap` extra.
- Add an opt-in real ROS 2/RMW record, validate, summarize, and replay integration test.
- Add a per-RMW integration matrix runner and opt-in ROS publisher baseline/capture benchmark harness.

## 0.1.0 — Initial MVP

- Record selected ROS 2 topics or all discovered topics to MCAP through rosbag2.
- Create unique run directories with atomic JSON manifests and artifact inventories.
- Stop by duration or Ctrl+C and retain failure logs.
- Inspect, replay, and view MCAP runs through rosbag2 and Rerun.
- Compare capture metadata and recorded artifact sizes.
- Add offline fake-command smoke tests, CI, setup documentation, timestamp guidance, architecture, troubleshooting, and roadmap.

This MVP has not been validated on a physical robot or a ROS 2 distribution from the sandbox environment.
