#!/usr/bin/env bash
# Phase 2 integration test: assembly_cell_demo with its default robots (two SO-101, an AMR and the
# OpenArm mobile manipulator mm_1 with its chest camera).
#
#   test/integration/run_assembly.sh [log_dir]
#
# check_assembly.py: camera image/rate/intrinsics, mm_1 arms + lift + mimic gripper on joint_command,
# its base on cmd_vel, IMU, TF. Needs the scenario's props synced (fac-arena assets sync assembly_cell_demo).
# Uses ROS_DOMAIN_ID=${FAC_ARENA_TEST_DOMAIN:-42}.
set -uo pipefail
set -m
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_it_assembly}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
export ROS_DOMAIN_ID="${FAC_ARENA_TEST_DOMAIN:-42}"
# shellcheck disable=SC1091
source "$HERE/lib.sh"

launch_bg "$LOG_DIR/launch.log" scenario:=assembly_cell_demo
if wait_ready "$LOG_DIR/launch.log" 300; then
  (cd "$HERE" && python3 check_assembly.py) >"$LOG_DIR/check.json"
  result "assembly_cell_demo (report: $LOG_DIR/check.json)" $?
else
  result "assembly_cell_demo (arena never became ready, see $LOG_DIR/launch.log)" 1
fi
stop_launch "ctrl_c_stops_run"
finish
