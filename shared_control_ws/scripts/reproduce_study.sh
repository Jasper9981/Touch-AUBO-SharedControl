#!/usr/bin/env bash
set -e
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# 会重新运行整个实验，创建新目录；不会覆盖已交付的数据。
exec "$root/run_python.sh" "$root/python/run_study.py" "$@"
