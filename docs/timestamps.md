# Timestamp and synchronization model

A robot log can carry several valid times for the same event. `ros2-trace` preserves the bag as recorded and does not silently rewrite message timestamps.

## Common time fields

- **Sensor/source time:** commonly `header.stamp`; intended to describe when a sensor measured or produced the data.
- **Bag log/receive time:** when rosbag2 recorded the message. It can include transport and executor delay.
- **Simulation time:** the `/clock` time published by a simulator. It may pause or jump relative to wall time.
- **Wall-clock time:** the host clock, useful for correlating with Linux and external logs when clocks are synchronized.
- **Host monotonic time:** a non-wall-clock counter suitable for ordering and measuring intervals on one host; it has no portable epoch.

These values are not interchangeable. A message with an old `header.stamp` and a recent bag timestamp may indicate buffering, transport delay, clock mismatch, or a publisher that stamps data differently.

## Practical rules

1. Use one clock policy for a capture. For a simulation, pass `--use-sim-time` and record `/clock` when available.
2. Keep source timestamps and bag timestamps in analysis. Do not drop one just because the viewer presents another as the primary scrub timeline.
3. Compare timestamps only after checking units, epoch, time zone, and clock source.
4. For multi-device experiments, synchronize host clocks or record a clock-offset estimate. A shared-looking timeline is not proof of synchronized hardware clocks.
5. The manifest records available OS, machine architecture, Python, ROS distribution, RMW implementation, and ROS domain ID values. It does not record the hostname or prove that clocks are synchronized.

## Host telemetry and inference sidecars

When enabled, `host-telemetry.jsonl` records sample wall-clock UTC, Unix nanoseconds, host monotonic nanoseconds, and best-effort system-wide CPU, memory, free-disk, and thermal-zone values. Missing readings are `null` or an empty temperature list. CPU percentage requires a prior sample, so the first sample may contain `null`. These values are not per-process measurements or calibrated device-health readings.

`inference-events.jsonl` records both host wall-clock and monotonic event times. The optional input timestamp is preserved as a non-negative integer, but the producer must document its unit and clock source. Neither sidecar is currently synchronized against ROS simulation time or displayed as a Rerun overlay.

## Viewer behavior

`ros2-trace view` passes the MCAP segments to Rerun. The current Rerun importer retains MCAP log and publish times as distinct timelines when present. Message-type conversion and available fields depend on the schema embedded in the MCAP and Rerun's decoder support. Check the source file and the viewer's decoder behavior when a custom type does not appear as an expected visualization.

`ros2-trace summarize` reports MCAP `log_time` bounds and per-topic message counts. It uses summary statistics when present and otherwise scans message records. The reported log-time values are nanoseconds and must not be substituted for a message's sensor `header.stamp`, ROS simulation time, or host wall-clock time.
