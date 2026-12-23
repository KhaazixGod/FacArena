#!/usr/bin/env bash
# Phase 2 integration test of the layout editor (/arena/export_layout).
#
#   test/integration/run_layout_export.sh [log_dir]
#
# Copies test/integration/scenarios/usd_props to log_dir (the service writes into the scenario file it
# was compiled from), launches the arena on the copy, moves two objects through
# simulation_interfaces/SetEntityState (as dragging them in the GUI would) and checks what
# /arena/export_layout writes back. Needs the props synced (run_usd_props.sh does that).
# Uses ROS_DOMAIN_ID=${FAC_ARENA_TEST_DOMAIN:-42}.
set -uo pipefail
set -m
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_it_layout}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
export ROS_DOMAIN_ID="${FAC_ARENA_TEST_DOMAIN:-42}"
# shellcheck disable=SC1091
source "$HERE/lib.sh"

SCEN="$LOG_DIR/usd_props"
rm -rf "$SCEN"
cp -r "$HERE/scenarios/usd_props" "$SCEN"
fac-arena assets sync "$SCEN/scenario.yaml" >"$LOG_DIR/sync.log" 2>&1  # file: assets are indexed by path
result "assets_sync (log: $LOG_DIR/sync.log)" $?

launch_bg "$LOG_DIR/launch.log" scenario:="$SCEN"
if wait_ready "$LOG_DIR/launch.log" 240; then
  python3 "$HERE/check_layout_export.py" --scenario "$SCEN/scenario.yaml" >"$LOG_DIR/check.json"
  result "layout_export (report: $LOG_DIR/check.json)" $?
else
  result "layout_export (arena never became ready, see $LOG_DIR/launch.log)" 1
fi
stop_launch "ctrl_c_stops_run"
finish
