#!/usr/bin/env bash
set -euo pipefail
usage() {
  echo "Usage: bash scripts/run_synthetic.sh [new-output-directory] [voxel-size-m] [true|false obstacle]"
}
if [[ "${1:-}" == --help ]]; then usage; exit 0; fi
if (( $# > 3 )); then usage >&2; exit 2; fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
out="${1:-$root/runs/synthetic-$(date -u +%Y%m%dT%H%M%SZ)}"
voxel="${2:-0.05}"
obstacle="${3:-true}"
if [[ "$obstacle" != true && "$obstacle" != false ]]; then usage >&2; exit 2; fi
bash "$root/scripts/check_env.sh"
mkdir -p "$(dirname "$out")"
mkdir "$out"
out="$(cd "$out" && pwd)"
printf 'voxel_size_m=%s\nobstacle=%s\nros_distro=%s\n' "$voxel" "$obstacle" "$ROS_DISTRO" > "$out/settings.txt"
git -C "$root" rev-parse HEAD >> "$out/settings.txt" 2>/dev/null || true
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv > "$out/gpu.csv"

ros2 launch rgbd_esdf_nav system.launch.py source:=synthetic navigation:=true \
  "voxel_size:=$voxel" "obstacle:=$obstacle" > "$out/system.log" 2>&1 &
system_pid=$!
monitor_pid=""
cleanup() {
  if [[ -n "$monitor_pid" ]]; then
    kill -INT "$monitor_pid" 2>/dev/null || true
    wait "$monitor_pid" 2>/dev/null || true
  fi
  kill -INT "$system_pid" 2>/dev/null || true
  wait "$system_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Waiting for populated ESDF slices. Logs: $out/system.log"
ros2 run rgbd_esdf_nav map_monitor --seconds 12 --output "$out/esdf_startup.json" \
  > "$out/esdf_startup.log" 2>&1 || {
    echo "Mapping did not produce valid observed slices; check $out." >&2
    exit 1
  }
kill -0 "$system_pid" 2>/dev/null || { echo "Launch exited; check $out/system.log." >&2; exit 1; }
ros2 run rgbd_esdf_nav map_monitor --seconds 30 --output "$out/esdf_run.json" \
  > "$out/esdf_run.log" 2>&1 &
monitor_pid=$!
nav_status=0
ros2 run rgbd_esdf_nav nav_benchmark --goals "$root/config/goals.json" \
  --output-dir "$out" --contact-topic /sim/contact_events || nav_status=$?
monitor_status=0
wait "$monitor_pid" || monitor_status=$?
monitor_pid=""
for kind in ply map; do
  suffix=nvblx
  if [[ "$kind" == ply ]]; then suffix=ply; fi
  timeout 20s ros2 service call "/nvblox_node/save_$kind" nvblox_msgs/srv/FilePath \
    "$(python3 -c 'import json, sys; print(json.dumps({"file_path": sys.argv[1]}))' "$out/scene.$suffix")" \
    > "$out/save_$kind.log" 2>&1 || true
done
if [[ ! -s "$out/scene.ply" || ! -s "$out/scene.nvblx" ]]; then
  echo "Map export incomplete. See $out/save_*.log." >&2
  exit 1
fi
echo "Results: $out"
if (( nav_status != 0 || monitor_status != 0 )); then exit 1; fi
