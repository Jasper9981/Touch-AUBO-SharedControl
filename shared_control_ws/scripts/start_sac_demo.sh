#!/usr/bin/env bash
set -e
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
policy="$root/artifacts/defense_pilot_v1/training/seed0/actor.txt"
[[ -f "$policy" ]] || { echo '先运行训练/复现实验生成 seed0/actor.txt。' >&2; exit 1; }
# 固定选择种子0作演示，不按测试成绩挑最好种子。显示器会明确标注 sac。
exec "$root/start_sim.sh" method:=sac "policy:=$policy" "$@"
