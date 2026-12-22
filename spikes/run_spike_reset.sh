#!/usr/bin/env bash
# Spike (a) + (b): start the Isaac side headless, run the ROS client against it.
#   spikes/run_spike_reset.sh [log_dir] [--fabric]   (extra arguments go to the sim side)
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_spikes}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$HERE/../scripts/env.sh"

# Until `ros-jazzy-simulation-interfaces` is installed, borrow the Jazzy build that
# Isaac Sim bundles -- symlinked one package at a time so nothing else of Isaac's
# private ROS copy (its rclpy, rcl, ...) shadows the system install.
if ! python3 -c "import simulation_interfaces" 2>/dev/null; then
  BUNDLE="$("$ISAAC_PYTHON" -c 'import isaacsim, os; print(os.path.dirname(isaacsim.__file__))')/exts/isaacsim.ros2.core/jazzy"
  SHIM="$LOG_DIR/simif_shim"
  mkdir -p "$SHIM/python" "$SHIM/lib"
  ln -sfn "$BUNDLE/rclpy/simulation_interfaces" "$SHIM/python/simulation_interfaces"
  ln -sf "$BUNDLE"/lib/libsimulation_interfaces__*.so "$SHIM/lib/"
  export PYTHONPATH="$SHIM/python:${PYTHONPATH:-}"
  export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$SHIM/lib"
  echo "using Isaac's bundled simulation_interfaces (shim in $SHIM)"
fi

# extra arguments go to the sim side, e.g. --fabric
"$ISAAC_PYTHON" "$HERE/spike_reset_rclpy.py" "${@:2}" >"$LOG_DIR/spike_reset_sim.log" 2>&1 &
SIM_PID=$!
trap 'kill -TERM $SIM_PID 2>/dev/null || true' EXIT

python3 "$HERE/spike_reset_client.py" --timeout 300 | tee "$LOG_DIR/spike_reset_report${2:+_${2#--}}.json"
kill -TERM "$SIM_PID" 2>/dev/null || true
wait "$SIM_PID" 2>/dev/null || true
echo "sim log: $LOG_DIR/spike_reset_sim.log"
