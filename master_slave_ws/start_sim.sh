#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/lu/master_slave_ws/devel/setup.bash
# 显式指定 AUBO 模型资源路径，避免其他工作空间中的同名包覆盖当前配置。
export ROS_PACKAGE_PATH="/home/lu/aubo_ws/src/aubo_i5_moveit_config:/home/lu/aubo_ws/src/aubo_robot/aubo_robot:$ROS_PACKAGE_PATH"
# 所有节点使用本机 ROS master；清除可能遗留的 ROS_HOSTNAME，保持地址约定一致。
export ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# 透传参数，例如 master:=mock、rviz:=false、control_mode:=segmented。
exec roslaunch touch_aubo_teleop sim.launch "$@"
