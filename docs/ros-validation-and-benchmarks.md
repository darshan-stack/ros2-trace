# ROS 2 validation and benchmark runbook

Use this runbook on a dedicated or disposable ROS 2 host. The tests create publishers, record MCAP, and replay onto a ROS graph. Do not run them on a domain that contains a robot, actuator subscribers, or other systems you do not control.

## Stage 1: qualify the real ROS/RMW path

### Prepare one target environment

Select one ROS distribution and record the OS/image and architecture. Install `rosbag2`, the distribution-matched MCAP storage plugin, and at least two RMW implementations you intend to support. Source ROS in the same Python environment that will run pytest; `rclpy`, `std_msgs`, and `ros2` must all be available there.

```bash
source /opt/ros/<distro>/setup.bash
sudo apt update
sudo apt install \
  ros-${ROS_DISTRO}-rosbag2 \
  ros-${ROS_DISTRO}-rosbag2-storage-mcap \
  ros-${ROS_DISTRO}-std-msgs \
  ros-${ROS_DISTRO}-rmw-fastrtps-cpp \
  ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
python3 -m pip install -e '.[dev,mcap,benchmark]'
ros2 doctor --report
```

Package names vary by ROS distribution. Confirm the installed RMW package names with `ros2 pkg list | grep '^rmw_'`; pass the implementation identifiers that ROS accepts in `RMW_IMPLEMENTATION`, commonly `rmw_fastrtps_cpp` and `rmw_cyclonedds_cpp`.

### Run the real record/replay test for each RMW

```bash
scripts/run_ros_integration_matrix.sh rmw_fastrtps_cpp rmw_cyclonedds_cpp
```

The runner verifies each RMW package is discoverable, selects it explicitly, and invokes the opt-in integration test. The test chooses a random isolated domain from 20–220, publishes a unique `std_msgs/msg/String` topic, records for three seconds, validates the run and MCAP summary, then replays to a subscriber. Commit-stamped logs include distro, RMW, OS/architecture, Python, rosbag2/MCAP plugin package prefixes, and test output; repeated runs do not overwrite prior logs. Logs are written under `artifacts/ros-integration/` by default. Set `ROS2_TRACE_INTEGRATION_RESULTS_DIR` to choose another directory.

Repeat this matrix for every ROS distribution you plan to support. Each combination is a separate result. A passing smoke test establishes that this small String-message workflow works; it does not qualify sensor QoS, a robot, or high-rate workloads.

**Stage 1 acceptance record:** save the exact git commit, distro, RMW identifier, OS/architecture, Python version, rosbag2 and MCAP-plugin package versions, command, log, run manifest, `ros2-trace validate` output, `ros2-trace summarize` output, and replay result. Do not label an unrun combination as supported.

## Stage 2: collect repeatable performance evidence

The benchmark harness runs two matched trials per case: a publisher-only baseline and the same publisher while `ros2-trace` records. It reports requested and achieved publish rate, offered publish calls, MCAP topic count, recorded/offered ratio, MCAP size and byte rate, sampled process-tree CPU/RSS, and stop-to-finalization time. This first harness uses synthetic `std_msgs/msg/String` messages. It is a repeatable smoke workload, not a substitute for realistic image, point-cloud, TF, and control-topic tests.

Warm up the host and ROS graph once, then run at least three repetitions for each workload. Keep CPU governor, power mode, storage location, RMW, and background load consistent. Run on representative hardware and a disposable data volume with sufficient free space.

```bash
source /opt/ros/<distro>/setup.bash
python3 -m pip install -e '.[dev,mcap,benchmark]'
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS2_TRACE_BENCH_REPEATS=3
export ROS2_TRACE_BENCH_DURATION=60
scripts/run_ros_bench_matrix.sh artifacts/benchmarks \
  50:64 \
  500:1024 \
  20:65536
```

Each `RATE_HZ:PAYLOAD_BYTES` case writes a JSON report, recorder log, and capture run under the requested output directory. The defaults cover small frequent messages, medium faster messages, and larger slower messages. Add cases that match your actual publisher rates and message sizes. Repeat the matrix under each supported RMW and distribution. Keep the output directory for evidence; the benchmark refuses to overwrite reports or existing capture directories.

A run's `recorded_over_offered_percent` is a coarse capture ratio, not a sequence-gap proof. The offered count is the publisher's number of `publish()` calls. For exact loss measurement, use an application message carrying sequence numbers and compare missing sequence values after deserialization. Repeat each case because process-tree CPU/RSS are sampled and may miss brief peaks. The script's publisher is part of the workload; compare its baseline CPU/RSS with the capture trial and inspect the recorder process-tree metrics separately.

The String harness does not model sensor serialization, conversion, loaned messages, or robot QoS. After the synthetic matrix, run the target simulator or robot with representative sensor publishers. Compare offered and recorded sequence counts for each topic, record the actual QoS and topic types, and include the bag summary and `ros2 bag info` output. Use a separate safe test domain and never replay into live control subscribers.

## Results ledger

Copy one row per tested ROS distribution/RMW combination. Keep raw JSON reports and logs beside the ledger or attach them to the release/CI run.

| Commit | OS / architecture | ROS distro | RMW | rosbag2 / MCAP plugin | Workload | Repetitions | Offered / recorded | CPU / peak RSS | MCAP MiB/s | Stop/flush seconds | Result / notes |
|---|---|---|---|---|---|---:|---:|---|---:|---:|---|
| _fill after running_ | | | | | | | | | | | |

## Set support thresholds after measuring

Do not invent a universal message-loss or recorder-overhead target before selecting hardware and workloads. First establish repeatable baseline values on the intended deployment platform. Then agree on explicit release gates, such as maximum sequence loss at each target rate, CPU and memory headroom, minimum free-disk margin, and maximum stop/flush time. Put the threshold and its owner beside each result so a future regression can be judged consistently.

Record accepted environment combinations and measured results in the [support matrix](support-matrix.md). Keep test and benchmark artifacts with the commit or release evidence they validate.
