# ros2-trace

**Record, replay, inspect, and compare ROS 2 runs locally.** `ros2-trace` wraps `rosbag2` to capture selected ROS 2 topics as MCAP, adds a reproducible run manifest, and opens recordings in the Rerun viewer.

This is an early, single-machine developer tool. It does not upload recordings, control a robot, diagnose the correctness of a controller, or claim that two runs are behaviorally equivalent.

## What it does

- Records selected topics or all discovered topics to MCAP through the ROS 2 `rosbag2` CLI.
- Writes an atomic `run.json` manifest with requested topics, command, timestamps, stop reason, artifacts, and their sizes.
- Stops cleanly after a requested duration or Ctrl+C so `rosbag2` can finalize its bag.
- Replays the bag into the currently active ROS 2 graph.
- Opens MCAP segments in [Rerun](https://rerun.io/) for synchronized visualization.
- Compares run metadata and recording sizes. This is metadata comparison only, not a signal-level or task-quality comparison.
- Validates standard PointCloud2 CDR envelopes and reports field/data bounds, frame IDs, empty clouds, and malformed-message counts without unpacking geometry.
- Produces a local evidence report; an explicit `analyze --ai` opt-in can request an explanation from a configured OpenAI-compatible API using minimized aggregate evidence only.
- Optionally samples Linux host CPU, memory, free disk, and thermal-zone values to a timestamped JSONL sidecar.
- Accepts low-volume inference events with model ID, latency, status, and an optional input timestamp.
- Accepts a versioned JSON run configuration with capture settings and optional experiment provenance.
- Browses existing run folders in a local, read-only dashboard with quality evidence, preflight checks, and run comparison.

## Requirements

- Linux with a sourced ROS 2 installation and `rosbag2`.
- The MCAP storage plugin for the installed ROS 2 distribution: `ros-$ROS_DISTRO-rosbag2-storage-mcap`.
- Python 3.10 or newer.
- Rerun is optional and only needed for the `view` command. Install with `python -m pip install rerun-sdk`.
- MCAP topic summaries are optional; install with `python -m pip install 'ros2-trace[mcap]'`.

The base tool has no Python runtime dependencies. The optional `mcap` extra powers topic summaries; ROS 2 and Rerun remain external tools.

## Install from a checkout

```bash
git clone https://github.com/darshan-stack/ros2-trace.git
cd ros2-trace
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

Open a new shell or source your ROS setup before using the CLI:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
ros2-trace doctor
```

`doctor` checks whether the ROS 2 CLI is reachable. The MCAP plugin is not actively probed because doing so safely would require starting a recording; install the distribution package listed above and run the smoke test in the setup guide.

## Quick start

Record only the topics needed to reconstruct a run. The `examples/robot-topics.txt` file is a starter list; edit it for your robot.

```bash
ros2-trace record \
  --output runs/pick-001 \
  --topics-file examples/robot-topics.txt \
  --host-telemetry --telemetry-interval 1 \
  --duration 30
```

Or name topics directly:

```bash
ros2-trace record -o runs/pick-002 \
  --topic /camera/image_raw \
  --topic /tf \
  --topic /tf_static \
  --topic /odom \
  --topic /joint_states \
  --topic /diagnostics
```

For repeatable captures, edit `examples/run-config.json` and pass it with `--config`:

```bash
ros2-trace record -o runs/pick-003 --config examples/run-config.json
```

The config is validated before `rosbag2` starts. Relative QoS and storage-config paths are resolved from the config file's directory. The normalized config is saved as `run-config.json` inside the run and included in the artifact inventory; robot/experiment IDs, labels, source revision, and operator metadata are copied to the manifest. Keep metadata non-sensitive: it is stored with the run and may identify equipment or experiments. See [the config schema](schemas/run-config-v1.schema.json).

Press Ctrl+C to stop early. Each run is written to a new directory; existing output directories are never overwritten.

Inspect, visualize, and replay a completed run:

```bash
ros2-trace inspect runs/pick-001
ros2-trace validate runs/pick-001
ros2-trace summarize runs/pick-001
ros2-trace view runs/pick-001
ros2-trace replay runs/pick-001 --rate 1.0
```

While the run is recording, an inference process can append a low-volume event:

```bash
ros2-trace event runs/pick-001 \
  --model detector-v3 \
  --latency-ms 12.4 \
  --status success \
  --input-timestamp-ns 1730000000000000000
```

Events go to `inference-events.jsonl`. The event timestamp is host wall-clock time; `--input-timestamp-ns` is preserved as supplied and is not assumed to share that clock. This command starts a process for each event, so use it for summaries or low-rate events, not per-frame telemetry. The sidecar is not yet overlaid in Rerun.

To compare the capture setup and file sizes of two runs:

```bash
ros2-trace compare runs/baseline runs/candidate
```

This comparison does not establish that the robot behaved better or worse. Use Rerun, task-specific metrics, and an explicitly aligned evaluation to assess behavior.

## Local dashboard

Start the read-only dashboard against a directory containing run folders (or directly against one run):

```bash
ros2-trace dashboard runs --open-browser
```

The server binds only to `127.0.0.1` (default port `8765`; use `--port` to change it). It reads manifests and artifacts in place; it does not start, stop, replay, modify, or upload runs. The Runs page supports search and status filtering; run details show structural validation, optional MCAP topic counts/rates, manifest context, telemetry, and the recorder log. MCAP summary reads are cached until a manifest or segment changes; if an MCAP lacks summary statistics, message counting may scan the full segment and add disk I/O. Preflight checks the sourced ROS environment, currently visible topics, MCAP plugin package visibility, and free disk space. Compare highlights topic/count/rate/log-time/configuration and artifact-size differences. Install `ros2-trace[mcap]` for message counts and rates; without it, structure checks still work but content-quality evidence is unavailable. Preflight requests `ros2 topic list -t` and `ros2 pkg prefix` only when the user runs checks. These are point-in-time observations, not claims of synchronized clocks or behavioral equivalence.

### Open recorded LiDAR point clouds in Rerun

With the `mcap` extra installed, run details include MCAP channel schema types. A topic with a recognized `sensor_msgs/msg/PointCloud2` schema is marked as a point-cloud topic. Select **Open run in Rerun** to open all MCAP segments from that run in the separately installed Rerun desktop viewer. Install both optional components in the Python environment used to run the dashboard:

```bash
python -m pip install -e '.[mcap]'
python -m pip install rerun-sdk
```

The `rerun` command must be on `PATH` when the dashboard starts. This launches Rerun; it does not embed a 3D canvas in the dashboard. Rerun reads the selected run's MCAP files and maps supported ROS 2 messages for visualization. The tool does not decode arbitrary custom messages, unpack point values, validate geometry, or overlay run telemetry. The launch endpoint accepts only a same-origin request from the loopback dashboard and passes validated in-run MCAP paths to Rerun without a shell.

### Compare LiDAR evidence across runs

Select two runs in **Compare runs** to compare PointCloud2 message counts, mean and maximum serialized payload sizes, MCAP log-time rate, maximum within-segment gap, and decoded CDR layout checks (frame IDs, field bounds, empty/malformed envelopes, and data/row lengths). The comparison also reports whether messages were recorded on the conventional `/tf` or `/tf_static` topics. Collecting these measurements streams the selected MCAP PointCloud2 messages, so comparison can add disk I/O for large bags. Gaps and rates use MCAP log timestamps, not sensor header stamps. Point values and geometry are not decoded, no pass/fail threshold is applied, and TF topic presence is not proof that a required transform exists for every cloud.

The **System model** page combines requested topics and recorded MCAP topics with literal topic references found in Behavior Tree XML and RViz configuration files. Point `--workspace` at the robot source tree and install the optional parser extra:

```bash
python -m pip install -e '.[mcap,graph]'
ros2-trace dashboard runs --workspace /path/to/robot_ws --open-browser
```

The inventory keeps each source file and BT step or RViz display attached to its topic. It lists configured BT steps and RViz displays separately from live ROS processes. Dynamic blackboard or launch substitutions are shown as unresolved references instead of guessed topic names. The live graph button queries `ros2 node list` and `ros2 node info` only when clicked; this is a snapshot of the current ROS graph, not the historical graph during the recording. The scanner reads only supported XML and RViz files, skips common build/output folders and symlinks, and applies file-count and file-size limits.

## Simulation time and timestamp alignment

For a ROS simulation that publishes `/clock`, pass `--use-sim-time`:

```bash
ros2-trace record -o runs/sim-001 --topics-file examples/robot-topics.txt \
  --use-sim-time --duration 20
```

Keep the message's sensor timestamp (commonly `header.stamp`) distinct from bag log/receive timestamps. They can differ because of transport delay or clock offsets. Rerun preserves MCAP log and publish timelines when available. See [timestamp and synchronization notes](docs/timestamps.md).

## Command reference

| Command | Purpose |
|---|---|
| `ros2-trace doctor` | Check ROS 2 command availability and report optional viewers/tools. |
| `ros2-trace record ...` | Create a new MCAP run directory and manifest; optionally use `--config FILE`. |
| `ros2-trace inspect PATH` | Print run manifest information; for a raw ROS 2 bag, delegate to `ros2 bag info`. |
| `ros2-trace validate PATH [--sha256]` | Check manifest status, artifact presence and sizes; optionally hash inventoried files. |
| `ros2-trace summarize PATH` | Report MCAP topics, message counts, and MCAP log-time bounds (requires the `mcap` extra). |
| `ros2-trace analyze RUN` | Combine structural validation, topic summaries, and PointCloud2 layout evidence. |
| `ros2-trace analyze RUN --ai` | Explicitly send minimized aggregate evidence to a configured AI provider for an explanation. |
| `ros2-trace view PATH` | Open MCAP file(s) using `rerun`. |
| `ros2-trace replay PATH` | Play a run or bag into the sourced ROS 2 graph. |
| `ros2-trace compare LEFT RIGHT` | Compare capture metadata and artifact byte sizes. |
| `ros2-trace event RUN ...` | Append one low-volume inference event while the run is recording. |
| `ros2-trace dashboard PATH [--workspace PATH] [--port PORT] [--open-browser]` | Browse runs and optionally map workspace Behavior Tree/RViz topic references. |

Options and exact syntax are available with `ros2-trace --help` and `ros2-trace COMMAND --help`.

## Documentation

- [Getting started and ROS 2 setup](docs/getting-started.md)
- [Architecture and run format](docs/architecture.md)
- [Timestamp and synchronization model](docs/timestamps.md)
- [Troubleshooting and safety](docs/troubleshooting.md)
- [Roadmap](docs/roadmap.md)
- [Support and validation matrix](docs/support-matrix.md)
- [Real ROS validation and performance benchmark runbook](docs/ros-validation-and-benchmarks.md)
- [AI agent handoff and end-to-end build plan](docs/agent-handoff.md)

## Development and tests

```bash
python -m pip install -e '.[dev]'
pytest
ruff check .
```

The automated CLI smoke test uses a fake `ros2` executable, so it can validate command construction, graceful stop, manifest creation, and viewer invocation without a ROS installation. It does not replace a real-robot or simulator test. See [getting started](docs/getting-started.md#real-ros-2-smoke-test) before recording robot data.

An opt-in integration test exercises real ROS 2/RMW record, MCAP validation/summary, and replay when run in a sourced and isolated ROS environment. It is skipped by default; see the [integration test instructions](docs/support-matrix.md#opt-in-ros-2rmw-integration-test). No ROS distribution or RMW is considered qualified until its results are recorded there.

The dedicated [ROS middleware GitHub Actions workflow](.github/workflows/ros2-integration.yml) provisions Humble and Jazzy and runs the smoke test under Fast DDS and Cyclone DDS, saving environment details and raw logs as CI artifacts. This adds real middleware regression coverage, but is not a production support claim: sensor QoS, representative hardware/workloads, loss and overhead thresholds, low-disk behavior, and recovery still require target-environment qualification.

`validate` is a read-only structural check. It does not parse MCAP records, verify topic counts, or establish message integrity. `--sha256` hashes the files in the saved artifact inventory (MCAP segments, rosbag metadata, and any inventoried sidecars/config) and can add substantial I/O for large runs.

`summarize` uses the optional `mcap` Python package to report topics, per-topic message counts, and log-time bounds from MCAP summary indexes when available; files without indexes are scanned. Reported times are MCAP log times, not sensor timestamps or evidence that clocks are synchronized.

`analyze RUN` combines artifact validation, topic summaries, and PointCloud2 CDR structure checks. Install the `mcap` extra first (`python -m pip install 'ros2-trace[mcap]'`). It reports field/data bounds, frame IDs, empty clouds, and malformed messages, but does not unpack point values, validate geometry, establish TF coverage, or score task quality. The analysis reads MCAP segments and may add disk I/O.

AI explanations are disabled unless explicitly requested with `ros2-trace analyze RUN --ai`. Configure `ROS2_TRACE_AI_API_KEY` and optionally `ROS2_TRACE_AI_BASE_URL` first. Only aggregate counts and validation totals are sent; the request excludes recordings, paths, host data, run/robot labels, topic names, and frame IDs. The configured provider processes that aggregate payload under its own data-handling terms. AI output is explanatory guidance, not a correctness or safety decision. Do not enable it where external processing is prohibited.

## Safety and privacy

Recordings stay on the local machine. Host provenance includes OS, machine architecture, Python version, and available ROS distribution, RMW, and ROS domain ID values; it does not record the hostname. Host telemetry is system-wide, best-effort, and not a per-process or calibrated hardware-health measurement. The program invokes `ros2` and `rerun` with argument arrays, not a shell command. `record` refuses to reuse an existing output directory. `--all` is opt-in because recording every topic can consume disk quickly. Replay publishes recorded messages onto the active ROS graph; isolate the target system or use a simulator if replay could trigger actuators.

## License

MIT. See [LICENSE](LICENSE).
