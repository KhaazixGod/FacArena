# Shared helpers of the integration test scripts; source it after `set -m` and scripts/env.sh.
#
#   launch_bg <log> <launch args...>  start arena.launch.py in its own process group (LAUNCH_PID)
#   wait_ready <log> <seconds>        wait for the runner's FAC_ARENA_READY line
#   spec_of <log>                     the run_spec.json the launch compiled
#   stop_launch <name>                Ctrl+C the launch group; a result line says whether all stopped in 30 s
#   result <name> <exit code>         print PASS/FAIL and count failures
# The EXIT trap SIGKILLs a launch that is still running, so a failing script leaves no Isaac Sim behind.

LAUNCH_PID=""
failures=0

launch_bg() {
  local log=$1; shift
  ros2 launch fac_arena_bringup arena.launch.py "$@" >"$log" 2>&1 &
  LAUNCH_PID=$!
}

group_alive() { kill -0 -- "-$1" 2>/dev/null; }

result() {
  if [[ $2 -eq 0 ]]; then echo "PASS $1"; else echo "FAIL $1"; failures=$((failures + 1)); fi
}

stop_launch() {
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

wait_ready() {
  for _ in $(seq 1 "$2"); do
    grep -q "FAC_ARENA_READY" "$1" && return 0
    kill -0 "$LAUNCH_PID" 2>/dev/null || return 1
    sleep 1
  done
  return 1
}

spec_of() {
  grep -oE "spec [^ ]+/run_spec\.json" "$1" | head -1 | cut -d' ' -f2
}

finish() {
  echo "logs in $LOG_DIR"
  if [[ $failures -eq 0 ]]; then echo "ALL PASSED"; else echo "$failures FAILED"; fi
  exit $(( failures > 0 ))
}
