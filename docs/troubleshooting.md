# Troubleshooting and safety

## `ros2` is not found

Source the ROS environment in the current shell, then retry:

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
which ros2
ros2-trace doctor
```

A virtual environment does not source ROS by itself.

## MCAP storage plugin error

Install the plugin that matches the sourced distribution:

```bash
sudo apt install ros-$ROS_DISTRO-rosbag2-storage-mcap
```

Then open a new shell, source the same ROS installation, and try a short simulator capture. The doctor command does not launch a recorder just to probe plugin availability.

## Bag has no messages or a topic is missing

Check the topic exists and inspect its QoS:

```bash
ros2 topic list
ros2 topic info /topic_name -v
```

A publisher/subscriber QoS mismatch can prevent recording. Pass a rosbag2 QoS override file with `--qos-overrides`. This tool passes that file through unchanged and does not infer a safe profile.

## No MCAP file or run is marked failed

Inspect `run.json` and `record.log`. Confirm the output directory was new, the rosbag2 process had permission to write there, the plugin loaded, and the stop was graceful. `ros2-trace` preserves failed run directories; it does not delete or overwrite them. Use a new output path for the next attempt.

## Service manager sends SIGTERM

While recording in the main thread, `ros2-trace` treats SIGTERM as a request to stop: it sends SIGINT to rosbag2, waits for its bounded flush period, inventories available artifacts, and writes a final manifest with `stop_reason: "termination_signal"`. A forced kill (SIGKILL), power loss, or abrupt interpreter failure cannot run this finalization path; such a run may retain `status: "recording"` and must be treated as incomplete. The tool does not repair or overwrite it automatically.

## Playback appears to move the robot

`ros2-trace replay` republishes messages into the active ROS graph. Controllers may respond to commands. Test replay in a simulator, a separate ROS domain, or a graph with control subscribers disconnected. Do not assume a recorded bag is passive.

## Timeline streams appear offset

Check `header.stamp`, MCAP log time, `/clock`, and host clocks separately. Confirm whether the run used simulated time. Do not compensate by shifting data until the source of the offset is understood.

## Disk use grows unexpectedly

Recording high-bandwidth camera or point-cloud topics can generate large files. Avoid `--all` unless you have checked available disk space. Prefer selecting required topics and limiting the duration. The current release does not automatically cap or rotate a run directory; MCAP file splitting can be configured through rosbag2's storage options where supported.

## Privacy

The CLI is local-first and does not upload data. MCAP files may contain images, maps, locations, identifiers, or other sensitive material. Treat run folders as sensitive data and manage retention, sharing, and deletion under your team's policies.
