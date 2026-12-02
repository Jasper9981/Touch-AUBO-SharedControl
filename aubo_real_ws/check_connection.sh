#!/usr/bin/env bash
set -e
# 不依赖 ROS，也不启动或登录机器人 SDK。
exec /usr/bin/python3 /home/lu/aubo_real_ws/tools/check_connection.py "$@"
