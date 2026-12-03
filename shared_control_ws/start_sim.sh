#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/environment.sh"
source "$teleop_root/devel/setup.bash"
source "$shared_root/devel/setup.bash"
export ROS_PACKAGE_PATH="$AUBO_MODEL_ROOT:${ROS_PACKAGE_PATH:-}"
export ROS_MASTER_URI=http://127.0.0.1:11313
export ROS_IP=127.0.0.1
unset ROS_HOSTNAME
# 每次运行自动生成配对的输入记录和控制证据；参数检查不创建实验目录。
shared_extra=()
if [[ " $* " != *" --nodes "* && " $* " != *" --dump-params "* ]]; then
  shared_run="$shared_root/results/live_$(date +%Y%m%d_%H%M%S_%N)"
  mkdir -p "$shared_run"
  shared_has_log=false; shared_has_record=false
  for shared_arg in "$@"; do
    [[ "$shared_arg" == log_file:=* ]] && shared_has_log=true
    [[ "$shared_arg" == record_file:=* ]] && shared_has_record=true
  done
  if ! $shared_has_log; then shared_extra+=("log_file:=$shared_run/control.csv"); fi
  if ! $shared_has_record; then shared_extra+=("record_file:=$shared_run/master_input.csv"); fi
  printf '本次证据目录: %s\n' "$shared_run"
fi
exec roslaunch touch_aubo_shared shared.launch "${shared_extra[@]}" "$@"
