#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
if [[ $# -eq 0 ]]; then set -- "${ROBOT_IP:-192.168.10.2}"; fi
exec /usr/bin/python3 "$TELEOP_ROOT/scripts/check_connection.py" "$@"
