#!/usr/bin/env bash
set -e
# 与仿真启动脚本加载相同的 ROS 环境和本机通信地址。
source /opt/ros/noetic/setup.bash
source /home/lu/master_slave_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# 诊断节点仅订阅话题，不发送控制指令。
exec rosrun touch_aubo_teleop diagnose.py
