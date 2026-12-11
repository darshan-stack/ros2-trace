# Architecture

## Current workflow

```text
CLI arguments
   ├── validate topic selection and output path
   ├── create a unique run directory and initial run.json
   └── start ros2 bag record --storage mcap
          ├── record.log captures rosbag2 stdout/stderr
          ├── Ctrl+C or duration sends SIGINT for a clean flush
          └── final run.json records status and artifact inventory

run directory ── replay ──> ros2 bag play ──> active ROS 2 graph
             └─ view ─────> Rerun CLI ──────> synchronized MCAP viewer
```

`ros2-trace` is an orchestration and run-provenance layer. It does not implement ROS 2 transport, deserialize every ROS message, or replace rosbag2. MCAP remains the data file format and Rerun is the first visualization adapter.

## Package boundaries

- `ros2_trace.cli` parses arguments and presents concise user-facing results.
- `ros2_trace.core` validates inputs, invokes external programs, writes manifests, inventories artifacts, and compares capture metadata.
- `run.json` is the portable run-level metadata contract. The bag itself stays in `bag/`.
- `record.log` preserves rosbag2 output for failures and operational debugging.

External commands are launched with argument arrays and `shell=False`. Paths are resolved before recording. Existing run directories are never overwritten.

## Run directory format

```text
<run-dir>/
├── run.json
├── record.log
└── bag/
    ├── metadata.yaml
    ├── *.mcap
    └── *.mcap  # optional additional segments
```

`run.json` uses `schema_version: 1` and records:

- `run_id`, `status`, `started_at`, `finished_at`, `elapsed_seconds`, `stop_reason`, and `return_code`.
- `storage_id` and a relative `bag_path`.
- `recording.topics`, `recording.all_topics`, `recording.use_sim_time`, and requested duration.
- Exact ros2 command arguments and the artifact paths and byte sizes.

Timestamps are UTC ISO 8601 strings. The artifact list is a size inventory, not a cryptographic integrity manifest. The checked-in [version 1 JSON Schema](../schemas/run-v1.schema.json) defines the on-disk contract. Schema changes that break consumers require a schema-version increment.

## Timestamp model

The recorder stores source messages in MCAP through rosbag2. It does not rewrite message headers or synchronize clocks. Sensor `header.stamp`, ROS simulation time, and bag log/receive time may represent different clocks. The viewer should preserve these distinctions. See [timestamps.md](timestamps.md).

## Failure handling

- Missing or conflicting topic selection fails before rosbag2 starts.
- An existing output directory is rejected to protect prior data.
- A duration stop or Ctrl+C sends SIGINT to the rosbag2 process group on POSIX systems, then waits for a bounded flush period.
- A manifest is atomically replaced at start and completion.
- A capture is marked complete only if rosbag2 returned acceptably and the bag contains metadata and at least one MCAP file.
- Failed outputs remain on disk with a `failed` manifest and `record.log`; users can inspect or remove them manually.

## Deliberately out of scope for 0.1

No dashboard server, cloud upload, robot control, hidden background daemon, automatic AI diagnosis, sensor synchronization correction, device-health collector, hardware-specific latency claim, or signal-level run comparison is included. Those features need explicit schemas, measurement semantics, permissions, and integration tests before they can be trusted.
