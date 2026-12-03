#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/scripts/environment.sh"
research_python=${SHARED_PYTHON:-python3}
exec "$research_python" "$@"
