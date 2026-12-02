#!/usr/bin/env python3
"""将已验证的工作空间源码同步到 Git 快照目录；不执行 Git 推送或机器人控制。"""
import argparse
import json
import shutil
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
WORKSPACES = {
    'master_slave_ws': ('touch_aubo_teleop', ('README.md', 'start_sim.sh', 'diagnose.sh', 'test_servo.sh')),
    'aubo_real_ws': ('aubo_real_monitor', ('README.md', 'start_monitor.sh', 'start_follow.sh',
                                      'check_connection.sh', 'show_diagnostics.sh', 'test_continuous.sh')),
}
SUFFIXES = {'.cpp', '.h', '.py', '.sh', '.yaml', '.rviz', '.srdf', '.msg', '.launch', '.xml', '.properties', '.conf', '.md'}
MANIFEST = REPO / '.workspace-sources.json'


def source_files(home):
    files = {}
    for name, (package, root_files) in WORKSPACES.items():
        workspace = home / name
        source = workspace / 'src' / package
        if not source.is_dir():
            raise RuntimeError('找不到源码包：' + str(source))
        candidates = list(source.rglob('*')) + [workspace / x for x in root_files]
        if name == 'aubo_real_ws':
            candidates += list((workspace / 'tools').glob('*.py'))
            candidates += list((workspace / 'tools').glob('*.sh'))
        for path in candidates:
            if '__pycache__' in path.parts or path.is_symlink() or not path.is_file():
                continue
            if path.suffix not in SUFFIXES and path.name not in ('CMakeLists.txt',) and path not in [workspace / x for x in root_files]:
                continue
            if path.stat().st_size > 1024 * 1024:
                raise RuntimeError('源码文件异常大，请人工检查：' + str(path))
            path.read_text(encoding='utf-8')  # 白名单仍须为文本，避免意外拷入二进制。
            relative = Path(name) / path.relative_to(workspace)
            files[str(relative)] = path
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace-home', type=Path, default=Path('/home/lu'))
    parser.add_argument('--check', action='store_true', help='只检查快照是否与工作空间一致')
    args = parser.parse_args()
    files = source_files(args.workspace_home)
    old = set(json.loads(MANIFEST.read_text())['files']) if MANIFEST.exists() else set()
    changed = [name for name, source in files.items()
               if not (REPO / name).is_file() or (REPO / name).read_bytes() != source.read_bytes()]
    removed = old - files.keys()
    if args.check:
        print('源码快照一致' if not changed and not removed else '源码快照需要同步')
        return 1 if changed or removed else 0
    # 只删除上次清单中归属于两个工作空间的快照，不操作原始工作空间或其他仓库文件。
    for name in removed:
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts or relative.parts[0] not in WORKSPACES:
            raise RuntimeError('非法快照路径：' + name)
        target = REPO / relative
        if target.is_file() and not target.is_symlink():
            target.unlink()
    for name in changed:
        target = REPO / name
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(files[name], target)
    MANIFEST.write_text(json.dumps({'files': sorted(files)}, ensure_ascii=False, indent=2) + '\n')
    print('已同步 %d 个源码/配置文件，更新 %d 个，移除 %d 个。' % (len(files), len(changed), len(removed)))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
