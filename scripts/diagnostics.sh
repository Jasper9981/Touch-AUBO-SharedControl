#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
teleop_load_workspace
case "${1:-real}" in
  real) teleop_master 11312; exec rostopic echo -n 1 /aubo_real/diagnostics;;
  sim) teleop_master 11311; exec rosrun touch_aubo_teleop diagnose.py;;
  *) echo 'Usage: diagnostics.sh [real|sim]' >&2; exit 2;;
esac
