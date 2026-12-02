#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
real=OFF; touch=ON
for arg in "$@"; do
  case "$arg" in --real) real=ON;; --mock-only) touch=OFF;; *) echo "Usage: $0 [--real] [--mock-only]" >&2; exit 2;; esac
 done
cd "$TELEOP_ROOT"
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_AUBO_REAL="$real" -DBUILD_TOUCH_DEVICE="$touch" -DAUBO_SDK_ROOT="${AUBO_SDK_ROOT:-}" -j2
