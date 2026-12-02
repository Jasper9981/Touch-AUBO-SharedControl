#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
teleop_load_workspace
teleop_master 11311
exec roslaunch --port=11311 touch_aubo_teleop sim.launch "$@"
