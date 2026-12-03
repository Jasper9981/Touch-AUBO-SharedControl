#!/usr/bin/env python3
"""固定配对场景评估三个实验，保存原始回合、逐帧轨迹与运行来源。"""
import argparse
import csv
import hashlib
import json
import time
from pathlib import Path

from environment import AuboEnv, ROOT

EXPERIMENTS = [(1, 'none'), (2, 'single'), (3, 'unseen')]


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--episodes', type=int, default=20)
    parser.add_argument('--seed', type=int, default=10000)
    parser.add_argument('--policy', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--fixed-weight', type=float, default=.5)
    parser.add_argument('--save-traces', action='store_true')
    parser.add_argument('--methods', nargs='+', choices=['manual', 'fixed', 'rule', 'sac'],
                        default=['manual', 'fixed', 'rule'])
    args = parser.parse_args()
    if not 0 <= args.fixed_weight <= 1:
        parser.error('fixed weight must be in [0,1]')
    if args.episodes < 1:
        parser.error('episodes must be positive')
    if 'sac' in args.methods and not args.policy:
        parser.error('--policy required for SAC; no silent rule fallback')
    out = args.output or ROOT / 'results' / time.strftime('evaluation_%Y%m%d_%H%M%S')
    out.mkdir(parents=True, exist_ok=False)
    policy_metadata = {}
    if args.policy and (args.policy.parent / 'metadata.json').exists():
        policy_metadata = json.loads((args.policy.parent / 'metadata.json').read_text())
    metadata = {
        'episodes': args.episodes, 'seed': args.seed, 'methods': args.methods, 'fixed_weight':args.fixed_weight,
        'policy': str(args.policy) if args.policy else None,
        'policy_sha256': hashlib.sha256(args.policy.read_bytes()).hexdigest() if args.policy else None,
        'policy_training_seed': policy_metadata.get('seed'),
        'save_traces': args.save_traces,
        'purpose': 'development comparison; not a final independent thesis test',
        'success_rule': 'within 0.015 m of goal after 1.4 s and no guarded stop',
        'source_sha256': {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
                          for path in [ROOT/'python/environment.py', ROOT/'python/evaluate.py',
                                       ROOT/'devel/lib/libshared_env.so']},
    }
    (out / 'evaluation.json').write_text(json.dumps(metadata, indent=2))
    rows, scenes = [], []
    with AuboEnv() as env:
        if args.policy:
            env.load_actor(args.policy)
        for experiment, kind in EXPERIMENTS:
            for episode in range(args.episodes):
                seed = args.seed + experiment * 100000 + episode
                for method in args.methods:
                    obs = env.reset(seed=seed, scenario=kind)
                    if method == args.methods[0]:
                        scenes.append({'experiment': experiment, 'seed': seed,
                                       'start': env.start.tolist(), 'obstacles': env.objects.tolist(),
                                       'goal': env.goal.tolist()})
                    reward_sum, trajectory = 0., []
                    while True:
                        # 主手参考只由场景种子和时间生成，不读取从臂状态改变人工路线。
                        action = env.predict_actor(obs) if method == 'sac' else env.baseline(method, obs, fixed=args.fixed_weight)
                        obs, reward, done, truncated, info = env.step(action)
                        reward_sum += reward
                        if args.save_traces:
                            position = env.position()
                            trajectory.append({
                                'step': env.steps, 'action': float(action),
                                'x': position[0], 'y': position[1], 'z': position[2],
                                'target_x': env.target[0], 'target_y': env.target[1],
                                'target_z': env.target[2], **info,
                            })
                        if done or truncated:
                            break
                    # 保护拒绝优先归类；不能把停在目标附近的保护触发算作避障成功。
                    outcome = 'guarded_stop' if info['blocked'] else (
                        'success' if info['success'] else 'timeout')
                    row = {'experiment': experiment, 'scenario': kind, 'seed': seed,
                           'method': method, 'training_seed': metadata['policy_training_seed'],
                           'outcome': outcome, 'return': reward_sum, **info}
                    rows.append(row)
                    if trajectory:
                        write_csv(out / 'traces' / f'exp{experiment}_{seed}_{method}.csv', trajectory)
            print('finished experiment', experiment, flush=True)
    write_csv(out / 'episodes.csv', rows)
    (out / 'scenes.json').write_text(json.dumps(scenes, indent=2))
    summary = []
    for experiment, _ in EXPERIMENTS:
        for method in args.methods:
            data = [r for r in rows if r['experiment'] == experiment and r['method'] == method]
            summary.append({
                'experiment': experiment, 'method': method, 'episodes': len(data),
                'success_rate': sum(r['outcome'] == 'success' for r in data) / len(data),
                'blocked_rate': sum(r['outcome'] == 'guarded_stop' for r in data) / len(data),
                'timeout_rate': sum(r['outcome'] == 'timeout' for r in data) / len(data),
                **{name: sum(r[key] for r in data) / len(data) for name, key in {
                    'mean_error': 'error', 'mean_time': 'time', 'mean_alpha': 'mean_alpha',
                    'tracking_rmse': 'tracking_rmse', 'correction_integral': 'correction_integral',
                }.items()},
            })
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    print('Saved:', out)


if __name__ == '__main__':
    main()
