#!/usr/bin/env bash
# 在原工作空间完成修改并验证后，同步源码、提交并推送；不运行机器人或修改网络。
set -euo pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$repo_dir"
prepare_only=false
if [[ "${1:-}" == "--prepare-only" ]]; then
  prepare_only=true
  shift
fi
message="${1:-Sync Touch-AUBO control workspaces}"
if [[ "$(git symbolic-ref --short HEAD)" != main ]]; then
  printf '%s\n' '请先切换到 main；本脚本不会自动切换或覆盖其他分支。' >&2
  exit 1
fi
remote_url=$(git remote get-url origin)
case "$remote_url" in
  https://github.com/Jasper9981/Touch-AUBO-SharedControl.git|https://github.com/Jasper9981/Touch-AUBO-SharedControl|git@github.com:Jasper9981/Touch-AUBO-SharedControl.git) ;;
  *) printf '%s\n' 'origin 与指定仓库不一致，已停止。' >&2; exit 1 ;;
esac
python3 tools/sync_workspace.py
python3 tools/sync_workspace.py --check
git add -- .gitignore .workspace-sources.json README.md tools master_slave_ws aubo_real_ws
if ! git diff --cached --quiet; then
  git commit -m "$message"
else
  printf '%s\n' '源码没有新的改动。'
fi
if [[ "$prepare_only" == true ]]; then
  printf '%s\n' '本地提交已准备；尚未推送。'
  exit 0
fi
# 普通快进推送，不使用 force；远程有新提交时由 Git 拒绝覆盖，需先人工合并。
git push --set-upstream origin main
