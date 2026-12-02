#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11312
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# 只读取现有跟随节点发布的 SDK 诊断，不另外登录机器人，不发控制命令。
exec rostopic echo -n 1 /aubo_real/diagnostics
