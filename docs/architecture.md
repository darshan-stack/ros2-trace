# Architecture

## Current workflow

```text
CLI arguments
   ├── validate topic selection and output path
   ├── create a unique run directory and initial run.json
   └── start ros2 bag record --storage mcap
          ├── record.log captures rosbag2 stdout/stderr
          ├── optional telemetry thread writes host-telemetry.jsonl
          ├── Ctrl+C or duration sends SIGINT for a clean flush
          └── final run.json records status and artifact inventory

run directory ── replay ──> ros2 bag play ──> active ROS 2 graph
             └─ view ─────> Rerun CLI ──────> synchronized MCAP viewer
inference producer ── event CLI ──> inference-events.jsonl
```

`ros2-trace` is an orchestration and run-provenance layer. It does not implement ROS 2 transport, deserialize every ROS message, or replace rosbag2. MCAP remains the data file format and Rerun is the first visualization adapter.

## Package boundaries

- `ros2_trace.cli` parses arguments and presents concise user-facing results.
- `ros2_trace.core` validates inputs, invokes external programs, writes manifests, inventories artifacts, and compares capture metadata.
- `run.json` is the portable run-level metadata contract. The bag itself stays in `bag/`.
- `record.log` preserves rosbag2 output for failures and operational debugging.
- `telemetry.py` samples best-effort Linux host metrics when telemetry is enabled.
- `inference-events.jsonl` stores low-volume inference summaries appended through the CLI.

External commands are launched with argument arrays and `shell=False`. Paths are resolved before recording. Existing run directories are never overwritten.

## Run directory format

```text
<run-dir>/
├── run.json
├── record.log
├── host-telemetry.jsonl       # optional
├── inference-events.jsonl     # optional
└── bag/
    ├── metadata.yaml
    ├── *.mcap
    └── *.mcap  # optional additional segments
```

`run.json` uses `schema_version: 1` and records:

- `run_id`, `status`, `started_at`, `finished_at`, `elapsed_seconds`, `stop_reason`, and `return_code`.
- `storage_id` and a relative `bag_path`.
- `host_context`, optional telemetry settings/result, and the inference-event sidecar path.
- `recording.topics`, `recording.all_topics`, `recording.use_sim_time`, and requested duration.
- Exact ros2 command arguments and the artifact paths, kinds, and byte sizes. Sidecars appear in the same inventory.

Timestamps are UTC ISO 8601 strings. The artifact list is a size inventory, not a cryptographic integrity manifest. The checked-in [run manifest schema](../schemas/run-v1.schema.json), [host telemetry schema](../schemas/host-telemetry-v1.schema.json), and [inference event schema](../schemas/inference-event-v1.schema.json) define the on-disk contracts. Schema changes that break consumers require a schema-version increment.

## Timestamp model

The recorder stores source messages in MCAP through rosbag2. Host telemetry and inference event time use host wall-clock UTC and monotonic clocks. An inference input timestamp is stored as supplied, without an assumed unit conversion or clock relationship. These JSONL sidecars are timestamped but are not yet loaded as Rerun overlays. The recorder does not rewrite message headers or synchronize clocks. Sensor `header.stamp`, ROS simulation time, and bag log/receive time may represent different clocks. See [timestamps.md](timestamps.md).

## Failure handling

- Missing or conflicting topic selection fails before rosbag2 starts.
- An existing output directory is rejected to protect prior data.
- A duration stop or Ctrl+C sends SIGINT to the rosbag2 process group on POSIX systems, then waits for a bounded flush period.
- A manifest is atomically replaced at start and completion.
- Event appends and final manifest/artifact inventory are serialized with a per-run advisory lock on Linux.
- A capture is marked complete only if rosbag2 returned acceptably and the bag contains metadata and at least one MCAP file.
- Failed outputs remain on disk with a `failed` manifest and `record.log`; users can inspect or remove them manually.

## Deliberately out of scope for the current release

No dashboard server, cloud upload, robot control, hidden background daemon, automatic AI diagnosis, sensor synchronization correction, per-process/device-health collector, hardware-specific latency claim, Rerun sidecar overlay, or signal-level run comparison is included. The middleware and hardware-communication plugin API is also not implemented; it needs explicit transport boundaries and measured latency/loss tests before it can be trusted.
