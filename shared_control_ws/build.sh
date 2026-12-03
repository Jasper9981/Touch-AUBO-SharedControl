#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/environment.sh"
[[ -f "$teleop_root/devel/setup.bash" ]] || { echo 'Build the repository root first: ./scripts/build.sh --mock-only' >&2; exit 1; }
source "$teleop_root/devel/setup.bash"
export ROS_PACKAGE_PATH="$AUBO_MODEL_ROOT:${ROS_PACKAGE_PATH:-}"
cd "$shared_root"
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release -j2
mkdir -p models
rosrun xacro xacro "$AUBO_MODEL_ROOT/aubo_gazebo/urdf/aubo_i5.xacro" > models/aubo_i5.urdf
