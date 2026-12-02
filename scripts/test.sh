#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
teleop_load_workspace
cd "$TELEOP_ROOT"
/usr/bin/python3 -m unittest discover -s src/touch_aubo_teleop/test -p 'test_*.py'
catkin_make test_servo -j2
teleop_test_dir=$(mktemp -d)
trap 'rm -rf -- "$teleop_test_dir"' EXIT
export TELEOP_TEST_URDF="$teleop_test_dir/aubo_i5.urdf"
export TELEOP_TEST_SRDF="$TELEOP_ROOT/src/touch_aubo_teleop/config/aubo_i5.srdf"
rosrun xacro xacro "$(rospack find aubo_gazebo)/urdf/aubo_i5.xacro" > "$TELEOP_TEST_URDF"
"$TELEOP_ROOT/devel/lib/touch_aubo_teleop/test_servo"
if [[ "${1:-}" == --real ]]; then
  catkin_make test_command_gate test_streaming -j2
  "$TELEOP_ROOT/devel/lib/aubo_real_monitor/test_command_gate"
  "$TELEOP_ROOT/devel/lib/aubo_real_monitor/test_streaming"
fi
