#!/usr/bin/env bash
# Phase 2 integration test of USD objects: test/integration/scenarios/usd_props.
#
#   test/integration/run_usd_props.sh [log_dir]
#
# 1. `fac-arena assets sync` for the scenario (NVIDIA props + file: USD/OBJ assets)
# 2. arena.launch.py with --verify: every object's bounding box matches its compiled footprint
# 3. check_usd_props.py: the lidar sees each prop at its footprint, the dynamic carton lands and stays
# Uses ROS_DOMAIN_ID=${FAC_ARENA_TEST_DOMAIN:-42}.
set -uo pipefail
set -m
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_it_usd}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
export ROS_DOMAIN_ID="${FAC_ARENA_TEST_DOMAIN:-42}"
SCEN="$HERE/scenarios/usd_props"
# shellcheck disable=SC1091
source "$HERE/lib.sh"

fac-arena assets sync "$SCEN/scenario.yaml" >"$LOG_DIR/sync.log" 2>&1
result "assets_sync (log: $LOG_DIR/sync.log)" $?

launch_bg "$LOG_DIR/launch.log" scenario:="$SCEN" runner_args:=--verify
if wait_ready "$LOG_DIR/launch.log" 240; then
  grep -q "VERIFY objects: 6/6 match" "$LOG_DIR/launch.log"
  result "objects_match_footprints" $?
  python3 "$HERE/check_usd_props.py" --spec "$(spec_of "$LOG_DIR/launch.log")" >"$LOG_DIR/check.json"
  result "lidar_sees_usd_props (report: $LOG_DIR/check.json)" $?
else
  result "usd_props (arena never became ready, see $LOG_DIR/launch.log)" 1
fi
stop_launch "ctrl_c_stops_run"
finish
