# Architecture

## Current workflow

```text
CLI arguments
   ├── validate topic selection and output path
   ├── create a unique run directory and initial run.json
   └── start ros2 bag record --storage mcap
          ├── record.log captures rosbag2 stdout/stderr
          ├── optional telemetry thread writes host-telemetry.jsonl
          ├── Ctrl+C, SIGTERM, or duration sends SIGINT for a clean flush
          └── final run.json records status and artifact inventory

run directory ── replay ──> ros2 bag play ──> active ROS 2 graph
             └─ view ─────> Rerun CLI ──────> synchronized MCAP viewer
inference producer ── event CLI ──> inference-events.jsonl
run folders + optional source workspace ── dashboard (127.0.0.1, read-only)
                                       ├── browse / detail / preflight / compare
                                       └── system model: run + BT XML + RViz config + on-demand live graph
```

`ros2-trace` is an orchestration and run-provenance layer. It does not implement ROS 2 transport, deserialize every ROS message, or replace rosbag2. MCAP remains the data file format and Rerun is the first visualization adapter.

## Package boundaries

- `ros2_trace.cli` parses arguments and presents concise user-facing results.
- `ros2_trace.core` validates inputs, invokes external programs, writes manifests, inventories artifacts, and compares capture metadata.
- MCAP topic/count summaries use the optional `mcap` Python package; base recording remains dependency-free.
- `run.json` is the portable run-level metadata contract. The bag itself stays in `bag/`.
- `record.log` preserves rosbag2 output for failures and operational debugging.
- `telemetry.py` samples best-effort Linux host metrics when telemetry is enabled.
- `inference-events.jsonl` stores low-volume inference summaries appended through the CLI.
- `ros2_trace.dashboard` serves a dependency-free local read-only interface. The filesystem and `run.json` remain authoritative; it discovers direct child run folders and never writes to run data.
- `ros2_trace.system_map` inventories Behavior Tree XML and RViz configuration when an explicit workspace root is provided. Literal topic references retain their source file and node/display context. Dynamic substitutions remain unresolved instead of being guessed.
- The dashboard's optional live graph query calls `ros2 node list` and bounded `ros2 node info` commands only after a user request. It is a snapshot of the current graph and is kept separate from run-time MCAP evidence.
- MCAP summaries retain channel schema names per topic. The run detail marks recognized `sensor_msgs/msg/PointCloud2` types and exposes a user-triggered launch into the external Rerun application when its CLI is installed.
- The dashboard viewer route is a bounded JSON POST that requires a loopback Host and matching HTTP Origin. It accepts only a selected run key, resolves it under the configured run root, rejects symlinked or escaping MCAP paths, and invokes `rerun` with an argument array. The viewer is not embedded in the dashboard, and the route does not modify run data.
- The selected-run comparison streams PointCloud2 records to measure serialized payload sizes and within-segment MCAP log-time gaps, then reports conventional `/tf` and `/tf_static` topic presence. A bounded CDR parser checks standard PointCloud2 field/layout metadata, frame IDs, empty clouds, and data/row lengths; it does not unpack point values, compare geometry, or claim a required transform is available.
- `ros2-trace analyze` combines structural validation and MCAP evidence. An explicit `--ai` option may send minimized aggregate counts to a configured OpenAI-compatible endpoint; it never uploads bags or identifiers and is not run automatically.

External commands are launched with argument arrays and `shell=False`. Paths are resolved before recording. Existing run directories are never overwritten.

## Run directory format

```text
<run-dir>/
├── run.json
├── run-config.json              # optional normalized request config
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
- Optional `run_context` fields for robot/experiment IDs, source revision, labels, and operator metadata. With `--config`, the normalized config is saved as `run-config.json` and inventoried as a `run_config` artifact.
- `recording.topics`, `recording.all_topics`, `recording.use_sim_time`, and requested duration.
- Exact `ros2` command arguments and the artifact paths, kinds, and byte sizes. Sidecars appear in the same inventory.

Timestamps are UTC ISO 8601 strings. The artifact list is a size inventory, not a cryptographic integrity manifest. The checked-in [run manifest schema](../schemas/run-v1.schema.json), [run config schema](../schemas/run-config-v1.schema.json), [host telemetry schema](../schemas/host-telemetry-v1.schema.json), and [inference event schema](../schemas/inference-event-v1.schema.json) define the on-disk contracts. Additive optional manifest fields remain compatible; schema changes that break consumers require a schema-version increment.

## Timestamp model

The recorder stores source messages in MCAP through rosbag2. Host telemetry and inference event time use host wall-clock UTC and monotonic clocks. An inference input timestamp is stored as supplied, without an assumed unit conversion or clock relationship. These JSONL sidecars are timestamped but are not yet loaded as Rerun overlays. The recorder does not rewrite message headers or synchronize clocks. Sensor `header.stamp`, ROS simulation time, and bag log/receive time may represent different clocks. See [timestamps.md](timestamps.md).

`validate` checks run status, safe artifact paths, artifact presence and byte sizes, and required bag metadata/MCAP segments. Its optional SHA-256 hashes cover only the artifact files listed in the manifest and add file-reading I/O. `summarize` uses MCAP summary statistics when present and scans messages if statistics are unavailable; it reports MCAP log times, not sensor/source time.

## Failure handling

- Missing or conflicting topic selection fails before rosbag2 starts.
- An existing output directory is rejected to protect prior data.
- A duration stop, Ctrl+C, or SIGTERM sends SIGINT to the rosbag2 process group on POSIX systems, then waits for a bounded flush period. SIGTERM is recorded as `termination_signal` after rosbag2 exits and the final manifest is written.
- A manifest is atomically replaced at start and completion.
- Event appends and final manifest/artifact inventory are serialized with a per-run advisory lock on Linux.
- A capture is marked complete only if rosbag2 returned acceptably and the bag contains metadata and at least one MCAP file.
- Failed outputs remain on disk with a `failed` manifest and `record.log`; users can inspect or remove them manually.

## Deliberately out of scope for the current release

No capture controls, cloud upload, robot control, hidden background daemon, automatic AI diagnosis, sensor synchronization correction, continuous per-process/device-health collection, hardware-specific latency claim, Rerun sidecar overlay, or signal-level run comparison is included. The opt-in AI explanation uses aggregate evidence only and is not a correctness or safety validator. The read-only dashboard binds to loopback and does not expose a control interface. The middleware and hardware-communication plugin API is also not implemented; it needs explicit transport boundaries and measured latency/loss tests before it can be trusted.
