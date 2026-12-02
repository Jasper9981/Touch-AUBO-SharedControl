#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/lu/master_slave_ws/devel/setup.bash
source /home/lu/aubo_real_ws/devel/setup.bash
export ROS_PACKAGE_PATH="/home/lu/aubo_ws/src/aubo_robot/aubo_robot:$ROS_PACKAGE_PATH"
export ROS_MASTER_URI=http://127.0.0.1:11312
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# 即使 TCP 握手成功，TUN 代理也可能未连接真实控制柜；先检查实际路由。
/home/lu/aubo_real_ws/tools/route_preflight.sh "$@"
# 默认只预览；motion_enabled:=true 才允许在有效按键使能后发送真机运动。
exec roslaunch --port=11312 aubo_real_monitor follow.launch "$@"
