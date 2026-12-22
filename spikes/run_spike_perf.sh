#!/usr/bin/env bash
# Spike (d): run spike_perf.py in a few configurations, sampling VRAM meanwhile.
#   spikes/run_spike_perf.sh [log_dir] [budget|breakdown]
#     budget    (default) N robots with/without RTX lidar, viewport and renderer variants
#     breakdown where the frame time goes: empty app, physics only, drive callback, physics Hz
#     options   mitigations: Fabric, physics Hz, raycast vs RTX lidar
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_spikes}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$HERE/../scripts/env.sh"
SET="${2:-budget}"
RESULTS="$LOG_DIR/perf_${SET}.jsonl"
: >"$RESULTS"

idle_vram() { nvidia-smi --query-gpu=memory.used --format=csv,noheader,nounits | head -1; }

run_config() {
  local name="$1"; shift
  local log="$LOG_DIR/perf_$name.log" vram="$LOG_DIR/perf_$name.vram"
  local base; base="$(idle_vram)"
  : >"$vram"
  ( while true; do idle_vram >>"$vram"; sleep 0.5; done ) &
  local sampler=$!
  "$ISAAC_PYTHON" "$HERE/spike_perf.py" "$@" >"$log" 2>&1 &
  local sim=$!
  local hz=""
  if [[ " $* " == *" --ros "* ]]; then
    # once it measures, check the scans really cross into ROS 2
    for _ in $(seq 1 240); do grep -q "measuring" "$log" && break; sleep 1; done
    hz="$(timeout 12 ros2 topic hz /amr_0/scan 2>/dev/null | grep -m1 "average rate" | awk '{print $3}' || true)"
    local topics; topics="$(ros2 topic list 2>/dev/null | grep -c '/scan$' || true)"
    hz="$hz scan_topics=$topics"
  fi
  wait "$sim" || true
  kill "$sampler" 2>/dev/null || true
  local peak; peak="$(sort -n "$vram" | tail -1)"
  local result; result="$(grep -m1 '^RESULT ' "$log" | cut -d' ' -f2- || echo '{}')"
  echo "{\"config\": \"$name\", \"vram_idle_mb\": $base, \"vram_peak_mb\": ${peak:-0}, \"scan_hz\": \"$hz\", \"result\": $result}" | tee -a "$RESULTS"
}

if [[ "$SET" == budget ]]; then
  run_config r8_nolidar            --robots 8
  run_config r8_nolidar_novp       --robots 8 --no-viewport
  run_config r4_lidar_ros          --robots 4 --lidar --ros
  run_config r8_lidar_ros          --robots 8 --lidar --ros
  run_config r8_lidar_ros_novp_rtl --robots 8 --lidar --ros --no-viewport --renderer RaytracedLighting
elif [[ "$SET" == options ]]; then
  run_config r8_novp_fabric             --robots 8 --no-viewport --fabric --sim-seconds 10
  run_config r8_novp_fabric_60hz        --robots 8 --no-viewport --fabric --physics-hz 60 --sim-seconds 10
  run_config r8_fabric                  --robots 8 --fabric --sim-seconds 10
  run_config r8_raycast_ros_novp_fabric --robots 8 --lidar --lidar-engine raycast --ros --no-viewport --fabric
  run_config r8_rtx_ros_novp_fabric     --robots 8 --lidar --ros --no-viewport --fabric
else
  run_config r0_novp               --robots 0 --no-viewport --sim-seconds 10
  run_config r8_novp_nodrive       --robots 8 --no-viewport --no-drive --sim-seconds 10
  run_config r8_novp               --robots 8 --no-viewport --sim-seconds 10
  run_config r8_novp_60hz          --robots 8 --no-viewport --physics-hz 60 --sim-seconds 10
fi
echo "results: $RESULTS"
