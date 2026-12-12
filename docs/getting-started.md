# Getting started

This guide gets `ros2-trace` from a clean checkout to a local MCAP run. The first live workflow assumes ROS 2 is already installed and sourced.

## 1. Install the package

```bash
git clone https://github.com/darshan-stack/ros2-trace.git
cd ros2-trace
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

In each shell used for ROS commands, source the ROS environment:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
```

Install the MCAP plugin that matches the same ROS distribution:

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-rosbag2-storage-mcap
```

Install Rerun only if you want the synchronized viewer:

```bash
python -m pip install rerun-sdk
```

Install the optional MCAP parser for topic/message-count summaries:

```bash
python -m pip install 'ros2-trace[mcap]'
```

Check the environment:

```bash
ros2-trace doctor
ros2 bag --help
```

The doctor command deliberately does not start a recording to test the MCAP plugin. A short smoke capture below verifies the actual plugin path.

## 2. Choose topics

Review `examples/robot-topics.txt` and replace the sample topic names with the topics published by your robot or simulator. Lines beginning with `#` are comments. Prefer a small set that can explain the event: sensor inputs, transforms, odometry or joint state, commands, diagnostics, and `/clock` when simulation time is used.

Inspect the available graph first:

```bash
ros2 topic list
ros2 topic info /camera/image_raw -v
```

For a topic with incompatible QoS, save rosbag2 QoS overrides and pass them using `--qos-overrides path/to/qos.yaml`. The override format is rosbag2's format; this project does not rewrite or guess QoS.

## 3. Record a short run

On a simulator or a safe, stationary robot, record a few seconds:

```bash
ros2-trace record -o runs/smoke-001 \
  --topic /tf \
  --topic /tf_static \
  --topic /odom \
  --host-telemetry --telemetry-interval 1 \
  --duration 5
```

For simulation, add `--use-sim-time` and include `/clock` if your setup publishes it. The command stops rosbag2 with an interrupt signal so it can flush the MCAP and metadata. If no duration is given, press Ctrl+C to stop.

For repeatable settings, edit `examples/run-config.json` and run `ros2-trace record -o runs/smoke-config --config examples/run-config.json`. A config selects either explicit `topics` or `all_topics: true`, not both. Relative QoS/storage paths are relative to the config file. Config keys and values are strict and versioned; operator metadata must be non-sensitive. The normalized config is copied into the run directory and inventoried so settings remain reviewable even if the source config changes.

A successful run should contain:

```text
runs/smoke-001/
├── run.json
├── record.log
├── host-telemetry.jsonl      # when --host-telemetry is enabled
└── bag/
    ├── metadata.yaml
    └── *.mcap
```

Check the result:

```bash
ros2-trace inspect runs/smoke-001
ros2-trace validate runs/smoke-001
ros2-trace summarize runs/smoke-001
mcap info runs/smoke-001/bag/*.mcap   # optional MCAP CLI
```

Inference integrations can append occasional events during recording:

```bash
ros2-trace event runs/smoke-001 --model detector-v1 --latency-ms 10.8 \
  --status success --input-timestamp-ns 1730000000000000000
```

This command is intended for low-volume summaries, not one subprocess per frame. Events are rejected after the manifest leaves `recording`. The timestamped JSONL sidecar is not yet drawn in the Rerun timeline.

The manifest marks a capture `complete` only when rosbag2 exits acceptably and both metadata and at least one MCAP artifact exist. A failed run is preserved for diagnosis and is not silently deleted.

## 4. View the synchronized capture

```bash
ros2-trace view runs/smoke-001
```

This opens all MCAP segments through the Rerun CLI. Rerun has built-in MCAP reading and visualization for common ROS 2 message types. If `view` is unavailable, open the `.mcap` file in the Rerun app or install `rerun-sdk`.

## 5. Replay into ROS 2

Start a simulator or a safe test graph, then run:

```bash
ros2-trace replay runs/smoke-001 --rate 1.0
```

Playback republishes messages onto the active ROS 2 graph. Do not replay onto a live robot with active control subscribers unless the system is isolated and you have confirmed the consequences. Use a simulator, namespace, remapping, or other ROS-level isolation as appropriate.

## 6. Compare two capture setups

Record a baseline and candidate run under different directories, then:

```bash
ros2-trace compare runs/baseline runs/candidate
```

The result compares topic sets, storage ID, simulation-time setting, and captured artifact sizes. It does not compare images, trajectories, inference quality, or robot outcomes. Those are future task-specific evaluation features.

## Real ROS 2 smoke test

The CI tests use fake executables and do not require ROS 2. Before using on a robot, run this sequence on the intended ROS host:

1. `source /opt/ros/$ROS_DISTRO/setup.bash`.
2. Install `ros-$ROS_DISTRO-rosbag2-storage-mcap`.
3. Start a simulator or a safe source of ROS messages.
4. Run a 5-second capture to a new folder.
5. Confirm `run.json` says `complete`, `metadata.yaml` and MCAP files exist, and `ros2 bag info runs/smoke-001/bag` succeeds.
6. Run `ros2-trace validate runs/smoke-001`; optionally add `--sha256` when the extra read I/O is acceptable. This checks saved artifact inventory, presence, and sizes, but does not parse MCAP messages or validate topic counts.
7. If the optional `mcap` extra is installed, run `ros2-trace summarize runs/smoke-001` and compare the reported topics, counts, and log-time bounds with the test workload.
8. Open the MCAP with Rerun and verify topic names and timestamps.
9. Replay only in a simulator or isolated ROS graph and confirm the expected topics appear.

Write down the simulator/robot and sensor clock configuration when sharing real-hardware test results. Host provenance is recorded in `run.json`; telemetry is system-wide and best-effort.
