#!/usr/bin/env bash
# 在 SDK 启动前检测明显的隧道误路由，不修改任何网卡或路由配置。
set -euo pipefail
robot_ip=192.168.10.2
check_route=true
for option in "$@"; do
  case "$option" in
    robot_ip:=*) robot_ip="${option#robot_ip:=}" ;;
    --dump-params|--nodes) check_route=false ;; # roslaunch 静态查看命令不启动节点。
  esac
done
if [[ "$check_route" == true ]]; then
  /usr/bin/python3 "$(dirname -- "${BASH_SOURCE[0]}")/check_connection.py" --route-only "$robot_ip"
fi
