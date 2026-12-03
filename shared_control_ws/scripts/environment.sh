#!/usr/bin/env bash
shared_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
teleop_root=$(cd -- "$shared_root/.." && pwd)
shared_source_ros() { source "${ROS_SETUP:-/opt/ros/noetic/setup.bash}"; }
shared_source_ros
if [[ -f "$teleop_root/config/local.env" ]]; then set -a; source "$teleop_root/config/local.env"; set +a; fi
if [[ -f "$shared_root/configs/local.env" ]]; then set -a; source "$shared_root/configs/local.env"; set +a; fi
: "${AUBO_MODEL_ROOT:?Set AUBO_MODEL_ROOT in ../config/local.env or configs/local.env}"
export ROS_PACKAGE_PATH="$AUBO_MODEL_ROOT:${ROS_PACKAGE_PATH:-}"
