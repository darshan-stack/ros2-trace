# AI agent handoff and end-to-end build plan

This guide lets a new developer or AI agent continue `ros2-trace` without the earlier chat. It records the current baseline, explains how to run and test the project, and defines the remaining implementation phases and completion gates. The guide is a plan; the checked-out code and its tests are the authority if later commits change the implementation.

## Start here when resuming work

Before editing, inspect the actual checkout. Do not reset, clean, or overwrite user changes.

```bash
git status --short --branch
git log -5 --oneline
git branch --show-current
```

The baseline captured for this guide is branch `feat/mcap-recorder-mvp` at commit `d1eb78b` (`Add host telemetry and inference event sidecars`). The earlier MVP commit is `97a8623`. Re-check the repository because this snapshot can become stale.

Read these files before changing behavior:

1. `README.md` for supported commands and user-facing limits.
2. `docs/architecture.md` for run layout and component boundaries.
3. `docs/timestamps.md` for clock semantics.
4. `docs/troubleshooting.md` for recording and replay safety.
5. `docs/roadmap.md` for shorter milestone status.
6. The relevant source, tests, and JSON Schemas for the feature being changed.

Keep work on the existing feature branch unless the repository owner asks for another branch. Make one focused increment at a time. Add or update tests and documentation with every behavior change. Run the complete local checks before committing. Never claim hardware validation based only on fake-command tests.

## Product goal and boundaries

`ros2-trace` is a local-first robotics flight recorder. It coordinates ROS 2 `rosbag2` recording to MCAP, keeps a run manifest and logs, supports replay and inspection, and opens MCAP files in Rerun. It should help robotics and Physical-AI developers reproduce, inspect, and compare experiments.

The current code has baseline host telemetry and low-volume inference-event capture. The next product direction is to harden those interfaces, then add a middleware and hardware-communication plugin interface. The plugin direction should make it possible to work across selected transport protocols without putting vendor-specific code in the recording core. It must be backed by measured latency and loss tests. Do not make latency or reliability claims before those measurements exist.

The current project does not control a robot, upload data, diagnose controller correctness, synchronize clocks, or establish behavioral equivalence between runs. Replay publishes recorded data to the active ROS graph. A controller subscribed to that graph may act on the replayed messages. Test replay in a simulator or isolated graph.

## Current implementation at the recorded baseline

The CLI currently supports:

- `record`: selected topics or `--all`, MCAP output through `ros2 bag record`, duration/Ctrl+C/SIGTERM graceful stop, optional QoS and storage configuration, optional host telemetry, and a validated JSON `--config` option.
- `inspect`: display run metadata or delegate bag information to ROS 2.
- `replay`: publish a run or bag into the active ROS graph.
- `view`: open MCAP segments in the Rerun CLI.
- `compare`: compare manifest settings and artifact sizes. It does not compare signal values or task outcomes.
- `validate`: read-only artifact inventory, path, presence, and size checks; optional `--sha256` hashes saved artifact files but does not parse MCAP records.
- `summarize`: optional `mcap`-backed topic counts and MCAP log-time bounds; uses summary statistics when present and scans when statistics are absent.
- `doctor`: report tool availability.
- `event`: append one low-volume inference event while a run manifest has `status: recording`.

A run directory contains `run.json`, `record.log`, a `bag/` directory, optional `run-config.json`, and optional JSONL sidecars. Config-driven runs preserve normalized capture settings and optional robot/experiment IDs, source revision, labels, and operator metadata. Host telemetry records Linux aggregate CPU percentage, memory totals, free disk, thermal-zone readings, wall-clock UTC, and host monotonic time. Unavailable readings use null or an empty list. These readings are best-effort host-wide values, not process-level usage or calibrated device-health measurements.

The inference event sidecar records model ID, latency, status, host wall-clock and monotonic event time, and an optional input timestamp. The input timestamp's unit and clock source are supplied by the producer. The `event` CLI starts a process for each event. It is for low-rate summaries, not per-frame logging. Neither JSONL sidecar is currently overlaid in Rerun.

A Linux advisory lock serializes event appends with final manifest and artifact inventory updates. Manifest, host telemetry, and inference event schemas are checked in under `schemas/`. The run manifest remains schema version 1; added metadata fields are optional in the schema for compatibility.

## Repository map

| Path | Role |
|---|---|
| `src/ros2_trace/cli.py` | Argument parsing and command dispatch. |
| `src/ros2_trace/core.py` | Topic validation, rosbag2 process lifecycle, manifest operations, event writes, replay, inspection, validation, MCAP summaries, and comparison. |
| `src/ros2_trace/config.py` | Dependency-free JSON run-config loading and validation. |
| `src/ros2_trace/telemetry.py` | Linux host context and optional telemetry JSONL writer. |
| `tests/test_core.py` | Core validation, artifact inventory, events, and lock behavior. |
| `tests/test_cli_smoke.py` | End-to-end CLI coverage with fake `ros2` and `rerun` executables. |
| `tests/test_telemetry.py` | Host telemetry sampling coverage. |
| `tests/test_schemas.py` | JSON Schema validation for run and sidecar records. |
| `tests/test_config.py`, `tests/test_validation.py`, `tests/test_mcap_summary.py` | Config loader, structural validation, and MCAP summary tests. |
| `schemas/run-v1.schema.json` | Run manifest contract. |
| `schemas/run-config-v1.schema.json` | Versioned run configuration contract. |
| `schemas/run-config-v1.schema.json` | Versioned run configuration contract. |
| `schemas/host-telemetry-v1.schema.json` | Host telemetry JSONL record contract. |
| `schemas/inference-event-v1.schema.json` | Inference JSONL record contract. |
| `.github/workflows/ci.yml` | GitHub Actions test, lint, and wheel build on Python 3.10–3.12. |
| `docs/` | User setup, architecture, timestamps, troubleshooting, support matrix, roadmap, and this handoff guide. |

## Set up the development environment

The package requires Python 3.10 or newer. The base package has no Python runtime dependencies; MCAP summaries require the optional `mcap` extra. ROS 2 and Rerun are external programs. Development extras install pytest, Ruff, JSON Schema validation, and the MCAP parser used by summary tests.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
```

Run the fast local checks from the repository root:

```bash
ruff check .
pytest -q
python -m compileall -q src tests
python -m pip wheel . --no-deps --wheel-dir /tmp/ros2-trace-wheel
```

Check the installed CLI surface:

```bash
ros2-trace --help
ros2-trace record --help
ros2-trace event --help
```

GitHub Actions runs tests, Ruff, and a wheel build on Python 3.10, 3.11, and 3.12. It does not install ROS 2 or validate real MCAP recording.

## Run a real ROS 2 smoke test

Install a ROS 2 distribution supported by the target robot or simulator. Source that installation in the same shell used for `ros2-trace`.

```bash
export ROS_DISTRO=jazzy  # replace with the installed distribution name
source /opt/ros/$ROS_DISTRO/setup.bash
sudo apt install ros-$ROS_DISTRO-rosbag2-storage-mcap
ros2-trace doctor
```

Inspect the graph and choose topics that actually exist. The example topic file is a template, not a guarantee that a given robot publishes those topics.

```bash
ros2 topic list
ros2 topic info /your/topic -v
ros2-trace record -o runs/smoke-001 \
  --topic /your/topic \
  --host-telemetry --telemetry-interval 1 \
  --duration 5
ros2-trace inspect runs/smoke-001
ros2 bag info runs/smoke-001/bag
```

Only run this test against a simulator or a safe, stationary setup. Open the bag in Rerun. Test replay only in a simulator or isolated ROS graph. Verify the captured topics, message counts, timestamps, and clean stop behavior. Record the ROS distribution, RMW implementation, hardware, sensor clock setup, and test outcome in the validation notes.

The recorded baseline was tested in a sandbox without `ros2`, `mcap`, or `rerun` installed. At that point, the local Python suite passed 24 tests and the wheel built, but physical ROS 2/MCAP validation remained pending. Check current CI and local test results rather than assuming those counts or statuses are still current.

## Data and time contracts

The run manifest is `run.json`. Its `schema_version` controls parsing. Paths stored in the manifest should be relative to the run directory unless there is a clear, documented reason otherwise. The artifact list records file kind and size. It is not a cryptographic integrity record.

Keep the following clocks distinct:

- Sensor/source time, often `header.stamp`.
- MCAP/rosbag log or receive time.
- ROS simulation time from `/clock`.
- Host wall-clock UTC.
- Host monotonic time, which is useful for elapsed time on the same host but has no portable epoch.

Never silently rewrite a source timestamp to make a visualization look aligned. Every timestamp field must name its clock, units, and origin. If an adapter cannot identify these details, record that uncertainty explicitly instead of presenting a false alignment.

When changing a persisted record, update its JSON Schema, schema tests, docs, and compatibility policy together. Additive optional fields can remain compatible. A breaking change requires a schema version and migration plan. Do not make `run.json` the dumping ground for unstructured plugin-specific payloads.

## End-to-end production build sequence

Complete phases in order unless a real blocker makes the dependency clear. Keep each phase reviewable and leave the branch testable.

### Phase 0: Re-establish the baseline

- Inspect the actual branch, status, latest commit, and existing changes.
- Install `.[dev]` and run Ruff, pytest, compileall, and wheel build.
- Review the latest CI result for the current commit.
- Check whether ROS 2, MCAP, and Rerun are installed on the execution environment.
- Write down what was tested and what was not.

**Exit gate:** the agent can state the exact baseline commit, test results, and hardware-validation status. No uncommitted user work is lost.

### Phase 1: Define supported environments and measurable requirements

Choose the ROS 2 distributions, Python versions, representative robot or simulator, and recording workloads that the project will support. Do not claim compatibility with every ROS 2 release just because the CLI calls `ros2`.

Set measurable limits with the project owner or measured representative hardware. Define acceptable recorder overhead, memory use, shutdown time, event loss, file-size behavior, and recovery behavior. Define which plugin protocols and devices matter first. Keep an explicit list of unsupported combinations.

**Exit gate:** a short requirements table identifies supported OS, Python, ROS 2/RMW, target hardware, sample workloads, and measurements to collect.

### Phase 2: Harden capture lifecycle and data integrity

Extend failure-injection and integration tests for startup errors, rosbag2 process failure, Ctrl+C, SIGTERM, abrupt process death, disk full, permission errors, interrupted writes, and repeated output paths. Decide how interrupted runs are detected and recovered on the next invocation. Preserve original run data and never repair a bag silently.

Review the run lock, atomic manifest replacement, output-directory creation, sidecar flushing, and final artifact inventory. A process crash must not leave a manifest that falsely says a capture completed. Keep disk limits or rotation explicit and configurable; never delete data automatically without a clear policy.

**Exit gate:** each failure mode has a test or a documented hardware test. The manifest status and logs describe the actual stop outcome. Artifact inventory is stable after finalization.

### Phase 3: Make run configuration and provenance reproducible

Design a validated run configuration for topics, QoS, storage, time policy, labels, robot identifier, experiment identifier, source revision, and optional operator-supplied metadata. Avoid secrets and personal data. Preserve the current CLI behavior while adding a documented config file.

Implement schema validation before recording. Add schema migration tests and document defaults. Capture rosbag2, ROS, RMW, and tool versions when they can be obtained without changing the running graph. Distinguish requested configuration from values observed at runtime.

**Exit gate:** a saved config plus manifest is enough to explain how the run was requested, which environment was observed, and which fields were unavailable.

### Phase 4: Validate MCAP artifacts and characterize recorder performance

Add optional bag summary and validation commands. Report topics, message counts, start/end times, storage metadata, and missing or malformed segments. Add checksums only as an opt-in because hashing large bags costs time and I/O. State exactly which files are hashed and when.

Benchmark representative image, point-cloud, transform, and control workloads. Measure throughput, CPU and memory overhead, message loss, disk growth, and stop/flush time. Compare values across storage settings and supported ROS distributions. Preserve raw benchmark scripts and hardware details.

**Exit gate:** validation has predictable output, and performance claims cite a repeatable workload and test environment. The default capture path remains simple and does not add unmeasured overhead.

### Phase 5: Provide an efficient inference-event API

The current `event` subprocess is a low-volume interface. Add an in-process Python API and a small adapter protocol before supporting frame-rate events. The API should validate event fields, identify model and version, record latency and outcome, and include explicit input-time units and clock origin.

For high-rate producers, use bounded queues and batching. Define backpressure, drop counters, shutdown flush, and behavior when storage fails. Do not block a real-time inference callback on disk I/O. Do not report a queued event as persisted before the writer confirms it. Keep the CLI as a convenient low-rate path.

**Exit gate:** unit and load tests show bounded memory, documented event-loss behavior, safe concurrent writes, and stable time semantics. The API handles producer shutdown and recorder shutdown in either order.

### Phase 6: Add synchronized sidecar visualization

Design how host telemetry and inference events enter Rerun. Use explicit timelines and clock metadata. Preserve the distinction between wall-clock, monotonic, ROS simulation, MCAP log time, and input message time. Add an alignment policy only when the clocks have a documented relation.

Test with known synthetic events and a bag whose expected ordering is fixed. Test missing timestamps, clock jumps, mixed simulated and wall time, large files, and viewer versions. Keep original sidecars available even when the visualization importer cannot decode them.

**Exit gate:** a user can inspect which clock each plot uses and reproduce the same overlay from the stored run. The viewer never implies that unaligned clocks are synchronized.

### Phase 7: Design and implement the middleware/hardware plugin layer

The plugin layer is a requested product direction, but it is not implemented in the current branch. First decide whether each plugin will bridge a device into ROS topics or capture protocol frames directly into MCAP. These are different interfaces and should not be mixed without a use case.

Keep transport-specific libraries out of the core package. Define a versioned plugin contract with explicit capabilities, configuration validation, lifecycle (`probe`, `start`, `stop`), health reporting, timestamp metadata, and error behavior. Discover plugins through an explicit registry or Python entry points. Require the operator to select and configure a plugin; do not start hardware I/O implicitly.

Treat plugins as hardware access. Default to capture-only behavior. Do not transmit commands or control actuators without a separate, explicit feature and safety review. The plugin must not guess timestamp units, hide dropped frames, or label host time as device time.

Start with one selected protocol and a fake adapter. Test hot unplug, timeout, malformed frames, buffer overflow, reconnect, shutdown, and partial failure. Measure end-to-end latency and loss at defined boundaries. Report p50, p95, and p99 only for a documented setup. Do not advertise “low latency” without published numbers and an executable benchmark.

**Exit gate:** the core works without optional plugins installed. A fake plugin passes lifecycle and failure tests. One real adapter passes a documented hardware test. Plugin compatibility and permissions are clear to the operator.

### Phase 8: Complete device telemetry and resource controls

The existing host sampler is system-wide and best-effort. Add per-process or device-specific metrics only when their source, units, permissions, and overhead are understood. Possible data sources include device counters or OS metrics, but each supported source needs tests and documentation.

Add a configurable disk-space warning and a clear policy for low-space behavior. Prefer stopping cleanly with a failed or partial manifest over silently losing messages. Do not silently delete or overwrite existing captures. Document retention as an operator responsibility unless an explicit managed-retention feature is approved.

**Exit gate:** telemetry sources are named and tested, missing metrics remain missing rather than fabricated, and resource-pressure behavior preserves the run's actual status.

### Phase 9: Release readiness and operations

Document installation for every supported ROS distribution and architecture. Test clean installation in fresh environments. Define a release versioning and deprecation policy for the CLI, manifest, sidecars, and plugins. Add changelog entries and migration instructions for schema changes.

Run the release checklist on a simulator and at least one representative real robot. Keep the robot/simulator, ROS/RMW versions, hardware, topic list, capture duration, bag validation, and results with the release evidence. Review privacy, local disk handling, permissions, and replay safety. Confirm CI is green on the exact commit being released.

**Exit gate:** a new operator can install, record, validate, inspect, replay safely, and understand supported limits using repository documentation alone. CI and the real-system smoke checklist pass for the release commit.

## Required checks for every implementation increment

Run at least the relevant subset of these checks and report exact results:

```bash
ruff check .
pytest -q
python -m compileall -q src tests
python -m pip wheel . --no-deps --wheel-dir /tmp/ros2-trace-wheel
```

When a change affects command syntax, also run `ros2-trace COMMAND --help` and update CLI tests. When a change affects data on disk, validate representative records against JSON Schemas. When a change affects rosbag2 behavior, run both fake-command tests and a real ROS 2 smoke test where the environment supports it. Keep the hardware test explicitly marked pending when it cannot be run.

Before committing, inspect `git diff --check`, `git status`, and the complete diff. Do not include generated bags, local virtual environments, credentials, or robot data in commits. Push only to the authorized repository and branch. Check CI for the pushed commit before saying it passed.

## Handoff prompt for a future AI agent

Copy this prompt into the next agent session, then include the repository link or open the repository task:

```text
Continue the ros2-trace project from `https://github.com/darshan-stack/ros2-trace`. First read `docs/agent-handoff.md`, then inspect git status, branch, and recent commits. Preserve uncommitted user changes. The handoff guide describes the current architecture, test commands, verified limits, and phased production build plan. Re-check the actual code because the guide's commit snapshot may be stale. Start with the earliest incomplete phase that is safe to complete in this environment. Implement one focused increment, add tests and documentation, run the relevant local checks, and report exactly what was verified. Do not claim ROS 2, MCAP, Rerun, or hardware validation unless you ran it on the stated environment. Keep replay safety, timestamp provenance, local data privacy, and the requested middleware/hardware plugin direction explicit. Do not overwrite or delete captured data.
```
