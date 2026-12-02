#!/usr/bin/env bash
set -e
source /opt/ros/noetic/setup.bash
source /home/lu/master_slave_ws/devel/setup.bash
export ROS_PACKAGE_PATH="/home/lu/aubo_ws/src/aubo_i5_moveit_config:/home/lu/aubo_ws/src/aubo_robot/aubo_robot:$ROS_PACKAGE_PATH"
# 在临时目录展开实际 AUBO 模型，退出时自动清理，无需启动 ROS master。
teleop_test_dir=$(mktemp -d /tmp/touch_aubo_servo_test.XXXXXX)
trap 'rm -rf -- "$teleop_test_dir"' EXIT
export TELEOP_TEST_URDF="$teleop_test_dir/aubo_i5.urdf"
export TELEOP_TEST_SRDF=/home/lu/master_slave_ws/src/touch_aubo_teleop/config/aubo_i5.srdf
rosrun xacro xacro /home/lu/aubo_ws/src/aubo_robot/aubo_robot/aubo_gazebo/urdf/aubo_i5.xacro > "$TELEOP_TEST_URDF"
# 运行滤波、限速、奇异位形与 AUBO 模型下的连续收敛测试。
/home/lu/master_slave_ws/devel/lib/touch_aubo_teleop/test_servo
