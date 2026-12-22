#!/usr/bin/env bash
# Phase 1 integration test: the four "done when" checks of docs/PLAN.md against the real launch.
#
#   test/integration/run_empty_hall.sh [log_dir]
#
# 1. a bad robots file fails before Isaac Sim starts (exit 1, a few seconds)
# 2. arena.launch.py empty_hall: topics, rates, scan, IMU, odom, cmd_vel, joint_command, TF chains
# 3. the same scenario with amr_1 moved in robots.yaml spawns it at the new pose
# After 2 and 3: Ctrl+C (SIGINT to the launch's process group) stops every process within 30 s.
# Uses ROS_DOMAIN_ID=${FAC_ARENA_TEST_DOMAIN:-42} so it does not talk to other ROS graphs.
set -uo pipefail
# job control: each launch gets its own process group, and background jobs do not ignore SIGINT
set -m
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/../.." && pwd)"
LOG_DIR="${1:-${TMPDIR:-/tmp}/fac_arena_it}"
mkdir -p "$LOG_DIR"
# shellcheck disable=SC1091
source "$ROOT/scripts/env.sh"
export ROS_DOMAIN_ID="${FAC_ARENA_TEST_DOMAIN:-42}"
SCEN_DIR="$ROOT/src/fac_arena_scenarios/scenarios/empty_hall"
failures=0

LAUNCH_PID=""
launch_bg() {  # launch_bg <log> [launch args...]; sets LAUNCH_PID (= its process group id)
  local log=$1; shift
  ros2 launch fac_arena_bringup arena.launch.py scenario:=empty_hall "$@" >"$log" 2>&1 &
  LAUNCH_PID=$!
}

group_alive() { kill -0 -- "-$1" 2>/dev/null; }

stop_launch() {  # stop_launch <name>: Ctrl+C the whole launch group, SIGKILL it after 30 s
  [[ -n "$LAUNCH_PID" ]] || return 0
  local start; start=$(date +%s)
  kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
  for _ in $(seq 1 60); do group_alive "$LAUNCH_PID" || break; sleep 0.5; done
  if group_alive "$LAUNCH_PID"; then
    kill -KILL -- "-$LAUNCH_PID" 2>/dev/null || true
    result "$1 (processes still running 30 s after SIGINT, killed)" 1
  else
    result "$1 ($(( $(date +%s) - start ))s)" 0
  fi
  wait "$LAUNCH_PID" 2>/dev/null || true
  LAUNCH_PID=""
}
trap '[[ -n "$LAUNCH_PID" ]] && kill -KILL -- "-$LAUNCH_PID" 2>/dev/null' EXIT

wait_ready() {  # wait_ready <log> <seconds>
  for _ in $(seq 1 "$2"); do
    grep -q "FAC_ARENA_READY" "$1" && return 0
    kill -0 "$LAUNCH_PID" 2>/dev/null || return 1
    sleep 1
  done
  return 1
}

result() {  # result <name> <exit code>
  if [[ $2 -eq 0 ]]; then echo "PASS $1"; else echo "FAIL $1"; failures=$((failures + 1)); fi
}

# --- 1. bad YAML is rejected before Isaac Sim starts --------------------------------------------
cat >"$LOG_DIR/bad_robots.yaml" <<'EOF'
robots:
  - {name: amr_1, profile: ridgeback, pose: {x: 45.0, y: 3.0}}
  - {name: amr_1, profile: ridgeback, spawn_point: dock_z}
EOF
start=$(date +%s)
timeout 60 ros2 launch fac_arena_bringup arena.launch.py scenario:=empty_hall robots:="$LOG_DIR/bad_robots.yaml" \
  >"$LOG_DIR/bad_yaml.log" 2>&1
code=$?
took=$(( $(date +%s) - start ))
grep -q "Isaac Sim was not started" "$LOG_DIR/bad_yaml.log" && [[ $code -ne 0 && $took -lt 15 ]]
result "bad_yaml_rejected_before_isaac (exit $code, ${took}s)" $?

# --- 2. full checks on the default robots.yaml ---------------------------------------------------
launch_bg "$LOG_DIR/launch_default.log"
if wait_ready "$LOG_DIR/launch_default.log" 240; then
  python3 "$HERE/check_empty_hall.py" --timeout 60 >"$LOG_DIR/check_default.json"
  result "empty_hall_default (report: $LOG_DIR/check_default.json)" $?
else
  result "empty_hall_default (arena never became ready, see $LOG_DIR/launch_default.log)" 1
fi
stop_launch "ctrl_c_stops_default_run"

# --- 3. moving amr_1 in robots.yaml moves its spawn ------------------------------------------------
sed -e 's/{name: amr_1, profile: ridgeback, spawn_point: dock_a}/{name: amr_1, profile: ridgeback, pose: {x: 5.0, y: 4.0}}/' \
  "$SCEN_DIR/robots.yaml" >"$LOG_DIR/moved_robots.yaml"
grep -q "x: 5.0, y: 4.0" "$LOG_DIR/moved_robots.yaml" || { echo "could not rewrite robots.yaml"; exit 2; }
launch_bg "$LOG_DIR/launch_moved.log" robots:="$LOG_DIR/moved_robots.yaml"
if wait_ready "$LOG_DIR/launch_moved.log" 240; then
  python3 "$HERE/check_empty_hall.py" --timeout 60 --quick --expect-y 4.0 >"$LOG_DIR/check_moved.json"
  result "spawn_follows_robots_yaml (report: $LOG_DIR/check_moved.json)" $?
else
  result "spawn_follows_robots_yaml (arena never became ready, see $LOG_DIR/launch_moved.log)" 1
fi
stop_launch "ctrl_c_stops_moved_run"

echo "logs in $LOG_DIR"
[[ $failures -eq 0 ]] && echo "ALL PASSED" || echo "$failures FAILED"
exit $(( failures > 0 ))
