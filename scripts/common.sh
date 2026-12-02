#!/usr/bin/env bash
# Shared environment; source this file rather than executing it.
TELEOP_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ -f "$TELEOP_ROOT/config/local.env" ]]; then
  set -a
  source "$TELEOP_ROOT/config/local.env"
  set +a
fi
source "${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
if [[ -n "${AUBO_MODEL_ROOT:-}" ]]; then
  export ROS_PACKAGE_PATH="$AUBO_MODEL_ROOT:${ROS_PACKAGE_PATH:-}"
fi
teleop_load_workspace() {
  if [[ ! -f "$TELEOP_ROOT/devel/setup.bash" ]]; then
    echo 'Build this checkout first: ./scripts/build.sh (or --real).' >&2; return 1
  fi
  source "$TELEOP_ROOT/devel/setup.bash"
  if [[ -n "${AUBO_MODEL_ROOT:-}" ]]; then export ROS_PACKAGE_PATH="$AUBO_MODEL_ROOT:$ROS_PACKAGE_PATH"; fi
}
teleop_master() {
  export ROS_MASTER_URI="http://127.0.0.1:$1"
  export ROS_IP=127.0.0.1
  unset ROS_HOSTNAME
}
