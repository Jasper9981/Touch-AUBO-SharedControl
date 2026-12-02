#!/usr/bin/env bash
# 不依赖 ROS、Touch 或 SDK 的源码检查。
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
python3 - <<'PY'
import ast
from pathlib import Path
import xml.etree.ElementTree as ET
for p in Path('src').rglob('*.py'): ast.parse(p.read_text(),filename=str(p))
for pattern in ['*.xml','*.launch','*.srdf']:
    for p in Path('src').rglob(pattern): ET.parse(p)
for folder in ['touch_aubo_teleop','aubo_real_monitor']:
    assert ET.parse(Path('src')/folder/'package.xml').getroot().findtext('name') == folder
for folder in ['src','scripts']:
    for p in Path(folder).rglob('*'):
        if p.is_file() and not p.is_symlink() and p.suffix in ['.py','.sh','.cpp','.h','.txt']:
            assert ('/'+'home/') not in p.read_text(), f'Absolute user path: {p}'
print('Python/XML/package/path checks passed')
PY
for script in scripts/*.sh; do bash -n "$script"; done
PYTHONPATH="$root/src/touch_aubo_teleop/src:${PYTHONPATH:-}" python3 -m unittest discover -s src/touch_aubo_teleop/test -p test_mapping.py
