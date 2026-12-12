#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 ]]; then
  echo "Usage: $0 OUTPUT_DIR [RATE_HZ:PAYLOAD_BYTES ...]" >&2
  echo "Example: ROS2_TRACE_BENCH_REPEATS=3 $0 artifacts/benchmarks 50:64 500:1024 20:65536" >&2
  exit 2
fi

output_dir="$1"
shift
if (($#)); then
  cases=("$@")
else
  cases=(50:64 500:1024 20:65536)
fi
repeats="${ROS2_TRACE_BENCH_REPEATS:-3}"
duration="${ROS2_TRACE_BENCH_DURATION:-30}"

if ! [[ "$repeats" =~ ^[1-9][0-9]*$ ]]; then
  echo "ROS2_TRACE_BENCH_REPEATS must be a positive integer." >&2
  exit 2
fi

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$output_dir"

for trial in $(seq 1 "$repeats"); do
  for case_spec in "${cases[@]}"; do
    if [[ "$case_spec" != *:* ]]; then
      echo "Invalid case '$case_spec'; expected RATE_HZ:PAYLOAD_BYTES." >&2
      exit 2
    fi
    rate="${case_spec%%:*}"
    payload="${case_spec#*:}"
    report="$output_dir/trial-${trial}-rate-${rate}-bytes-${payload}.json"
    echo "==> trial=$trial rate=${rate}Hz payload=${payload}B duration=${duration}s"
    python3 "$repo_root/scripts/benchmark_ros2.py" \
      --rate "$rate" \
      --payload-bytes "$payload" \
      --duration "$duration" \
      --output "$report"
  done
done

echo "Benchmark reports saved in: $output_dir"
