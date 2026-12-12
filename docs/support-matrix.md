# Support and validation matrix

This is an evidence ledger, not a claim that every listed environment is production-qualified. Update it with the exact commit, environment, workload, and raw results when validation is performed.

## Current support evidence

| Area | Current scope/evidence | Status and limit |
|---|---|---|
| Operating system | Linux is the documented target; CI runs on `ubuntu-latest`. | Package, fake-command, and unit checks pass in this sandbox. No hardware qualification is implied. |
| Python | Package metadata requires Python 3.10+. CI is configured for 3.10, 3.11, and 3.12. | Check the current CI result for the exact revision; the local session used Python 3.12. |
| ROS 2 distribution | No distribution is declared as production-qualified. | Real ROS record/replay smoke jobs passed for Humble and Jazzy on commit `409728010cd10ffeae91b57c7008dfc16865b6ec`; fake-command tests alone do not establish compatibility. |
| RMW implementation | None qualified for production. | Fast DDS and Cyclone DDS each passed the smoke test on both configured distributions. This is software integration evidence only, not robot, sensor-QoS, workload, or reliability qualification. |
| MCAP storage plugin | Must match the sourced ROS distribution. | The workflow-installed rosbag2 MCAP plugin participated in the four passing ROS matrix jobs. The local sandbox still does not contain `ros2` or that plugin. |
| MCAP parser | Optional `mcap` extra; tested with generated MCAP fixtures. | The four live ROS jobs also summarized rosbag2-generated MCAP files; this does not qualify other plugin or parser versions. |
| Rerun | Optional external viewer. | The local environment has no `rerun` executable; no viewer-version matrix has been tested. |
| Target platform/workloads | Simulator or representative robot and topic set are not yet selected in this environment. | Choose the target with the project owner; keep replay isolated from live control subscribers. |

## Measurements still to define and collect

Do not publish performance or reliability thresholds until the target hardware and representative workloads are selected. Record the threshold owner and evidence for each row.

| Measurement | Required workload/context | Current target | Evidence to collect |
|---|---|---|---|
| Recorder overhead | Idle baseline and concurrent capture of image, point-cloud, TF, and control topics | Not set | CPU and memory delta, sampling method, ROS/RMW versions, hardware model |
| Throughput and loss | Known publisher rates and payload sizes per topic | Not set | Offered/recorded message counts, byte rates, sequence-gap method, bag summary |
| Disk growth | Representative message mix and duration | Not set | Bytes per second by workload and storage configuration |
| Stop/flush time | Duration stop, Ctrl+C, SIGTERM, and process exit | Not set | Stop-to-child-exit timing, final manifest status, artifact validation |
| Event loss | Inference-event rates to be supported | Not set | Producer rate, accepted/persisted/dropped counts and bounded-memory evidence |
| Low-disk behavior | Controlled near-full filesystem on a disposable test volume | Not set | Warning/stop behavior, return status, preservation of partial data |
| Recovery behavior | Abrupt process termination on a disposable capture | Not set | Stale manifest state, detection procedure, confirmation no automatic bag repair occurs |

## Required real-system validation record

Before calling a ROS distribution/RMW/robot combination supported, record: exact ros2-trace commit; OS/architecture; Python version; ROS distribution; RMW; rosbag2 and storage plugin versions; simulator/robot and hardware; topics and QoS; sensor/source clock policy; test duration; `ros2-trace validate` output; MCAP summary and `ros2 bag info`; Rerun version/results; replay isolation; and any failure or loss observations.

The sandbox used for the current development increment does not have `ros2`, the MCAP storage plugin, or `rerun` installed. Simulator, robot, target-workload, and viewer validation remain pending.

The dedicated [ROS 2 middleware workflow](../.github/workflows/ros2-integration.yml) provisions Humble and Jazzy container images and runs a separate job for each of `rmw_fastrtps_cpp` and `rmw_cyclonedds_cpp`. Each job uploads environment metadata and raw test output. The four jobs passed for commit `409728010cd10ffeae91b57c7008dfc16865b6ec` in [workflow run 48969344413](https://github.com/darshan-stack/ros2-trace/actions/runs/48969344413). This is generated-String smoke-test evidence only and does not by itself qualify a production deployment.

## Opt-in ROS 2/RMW integration test

The integration test exercises this CLI against a sourced ROS 2 installation: it publishes generated `std_msgs/msg/String` messages, records the unique topic with `ros2 bag record`, validates and summarizes the resulting MCAP, then replays it to an isolated subscriber. It is marked `integration` and skipped in ordinary test runs unless explicitly enabled. This validates one selected ROS distribution and RMW only; it does not qualify a robot, simulator, QoS profile, sensor workload, or alternate RMW.

Run it on a disposable or otherwise isolated ROS 2 host where the matching rosbag2 MCAP plugin is installed. Choose an RMW implemented and installed on that host, and keep the selected domain isolated from other ROS systems. The test chooses a random domain from 20–220 unless `ROS2_TRACE_INTEGRATION_DOMAIN_ID` is set; a chosen value must be unused and isolated. The generated topic name is unique, but domain isolation is still required because ROS discovery and replay operate on the real graph.

```bash
source /opt/ros/<your-distro>/setup.bash
python3 -m pip install -e '.[dev,mcap]'
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp  # set to an installed RMW on this host
export ROS2_TRACE_RUN_REAL_INTEGRATION=1
# Optional: choose an unused, isolated domain ID in the supported 0–232 range.
# export ROS2_TRACE_INTEGRATION_DOMAIN_ID=177
pytest -q -s tests/integration/test_real_ros2.py
```

The test reports the ROS distribution, selected RMW, domain, and message counts. Preserve that output with the exact commit and installed ROS/rosbag2/plugin versions when updating the validation record above. A skip or a passing test in a different environment is not evidence for the current sandbox or for untested configurations.
