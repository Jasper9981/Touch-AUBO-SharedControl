#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
teleop_load_workspace
teleop_master 11312
"$TELEOP_ROOT/scripts/route_preflight.sh" "robot_ip:=${ROBOT_IP:-192.168.10.2}" "$@"
# 默认预览；只有显式 motion_enabled:=true 才发送运动。
exec roslaunch --port=11312 aubo_real_monitor follow.launch "robot_ip:=${ROBOT_IP:-192.168.10.2}" "$@"
