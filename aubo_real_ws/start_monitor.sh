#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/lu/aubo_real_ws/devel/setup.bash
export ROS_PACKAGE_PATH="/home/lu/aubo_ws/src/aubo_robot/aubo_robot:$ROS_PACKAGE_PATH"
# 真机只读检查使用独立 master，与原仿真的 11311 端口隔离。
export ROS_MASTER_URI=http://127.0.0.1:11312
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
/home/lu/aubo_real_ws/tools/route_preflight.sh "$@"
exec roslaunch --port=11312 aubo_real_monitor monitor.launch "$@"
