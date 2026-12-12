#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 RMW_IMPLEMENTATION [RMW_IMPLEMENTATION ...]" >&2
  echo "Example: $0 rmw_fastrtps_cpp rmw_cyclonedds_cpp" >&2
  exit 2
fi

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "ROS_DISTRO is unset. Source the target ROS 2 distribution first." >&2
  exit 2
fi
if ! command -v ros2 >/dev/null 2>&1; then
  echo "ros2 is not on PATH. Source the target ROS 2 distribution first." >&2
  exit 2
fi

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
results_dir="${ROS2_TRACE_INTEGRATION_RESULTS_DIR:-$repo_root/artifacts/ros-integration}"
mkdir -p "$results_dir"

for rmw in "$@"; do
  safe_rmw="${rmw//[^a-zA-Z0-9_.-]/_}"
  run_stamp="$(date -u +%Y%m%dT%H%M%SZ)-$(git -C "$repo_root" rev-parse --short HEAD)"
  log_file="$results_dir/${ROS_DISTRO}-${safe_rmw}-${run_stamp}.log"
  echo "==> ROS_DISTRO=$ROS_DISTRO RMW_IMPLEMENTATION=$rmw"
  if ! ros2 pkg prefix "$rmw" >/dev/null 2>&1; then
    echo "RMW package '$rmw' is not discoverable in this sourced environment." >&2
    exit 2
  fi
  {
    echo "commit=$(git -C "$repo_root" rev-parse HEAD)"
    echo "ros_distro=$ROS_DISTRO"
    echo "rmw_implementation=$rmw"
    echo "os_arch=$(uname -srm)"
    echo "python=$(python3 --version 2>&1)"
    echo "rosbag2_prefix=$(ros2 pkg prefix rosbag2)"
    echo "mcap_plugin_prefix=$(ros2 pkg prefix rosbag2_storage_mcap)"
    echo "rmw_prefix=$(ros2 pkg prefix "$rmw")"
    echo
  } | tee "$log_file"
  (
    cd "$repo_root"
    ROS2_TRACE_RUN_REAL_INTEGRATION=1 \
      RMW_IMPLEMENTATION="$rmw" \
      python3 -m pytest -q -s tests/integration/test_real_ros2.py
  ) 2>&1 | tee -a "$log_file"
done

echo "Integration logs saved under: $results_dir"
