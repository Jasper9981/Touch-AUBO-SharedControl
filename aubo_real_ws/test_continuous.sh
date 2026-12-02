#!/usr/bin/env bash
# 离线测试模型与控制计算，不启动 ROS master，不连接 SDK/机器人。
set -e
source /home/lu/master_slave_ws/devel/setup.bash
source /home/lu/aubo_real_ws/devel/setup.bash
export ROS_PACKAGE_PATH="/home/lu/aubo_ws/src/aubo_robot/aubo_robot:$ROS_PACKAGE_PATH"
real_test_dir=$(mktemp -d /tmp/aubo_real_continuous_test.XXXXXX)
trap 'rm -rf -- "$real_test_dir"' EXIT
export TELEOP_TEST_URDF="$real_test_dir/aubo_i5.urdf"
export TELEOP_TEST_SRDF=/home/lu/aubo_real_ws/src/aubo_real_monitor/config/aubo_i5.srdf
rosrun xacro xacro /home/lu/aubo_ws/src/aubo_robot/aubo_robot/aubo_gazebo/urdf/aubo_i5.xacro > "$TELEOP_TEST_URDF"
exec_result=0
/home/lu/aubo_real_ws/devel/lib/aubo_real_monitor/test_streaming || exec_result=$?
exit "$exec_result"
