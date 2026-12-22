#!/usr/bin/env bash
# Environment for FacArena. Source it, don't run it:
#
#   source scripts/env.sh
#
# Sets up ROS 2 Jazzy, this workspace's install/ (if built) and the Isaac Sim
# interpreter the arena runner uses. Every variable can be overridden by
# exporting it before sourcing.

_fac_arena_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

export FAC_ARENA_ROOT="$_fac_arena_root"
export FAC_ARENA_CACHE="${FAC_ARENA_CACHE:-$HOME/.cache/fac_arena}"
# Isaac Sim 6.0 pip install; its Python is 3.12, the same as Jazzy's, so the
# arena runner can import this workspace's Python packages directly.
export ISAAC_PYTHON="${ISAAC_PYTHON:-$HOME/env_isaac/bin/python3}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

# ROS setup scripts read variables they never define, which trips `set -u`.
_fac_arena_had_u=0
if [[ $- == *u* ]]; then _fac_arena_had_u=1; set +u; fi
# shellcheck disable=SC1090
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ -f "$_fac_arena_root/install/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$_fac_arena_root/install/setup.bash"
fi
if (( _fac_arena_had_u )); then set -u; fi
unset _fac_arena_had_u _fac_arena_root

if [[ ! -x "$ISAAC_PYTHON" ]]; then
  echo "warning: ISAAC_PYTHON=$ISAAC_PYTHON not found;" \
       "export ISAAC_PYTHON=/path/to/env_isaac/bin/python3" >&2
fi
