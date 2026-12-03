#!/usr/bin/env python3
"""训练 SAC 自主权重，记录来源并导出 C++ 可部署策略；不自动切换在线控制器。"""
import argparse
import hashlib
import json
import platform
import time
from pathlib import Path

import numpy as np
import torch

from environment import AuboEnv, ROOT
from sac import SAC


def source_manifest():
    """记录实际使用的源码/模型/原生库，以免不同版本实验混用。"""
    paths = [
        'python/environment.py', 'python/sac.py', 'python/settings.py', 'python/train.py',
        'src/touch_aubo_shared/src/offline_env.cpp',
        'src/touch_aubo_shared/include/touch_aubo_shared/control.h',
        'devel/lib/libshared_env.so', 'models/aubo_i5.urdf',
        'src/omni_description/urdf/omni.urdf',
    ]
    return {name: hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in paths}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steps', type=int, default=100000)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--ablation', choices=['none', 'no_intent', 'no_smooth'], default='none')
    args = parser.parse_args()
    if args.steps < 1:
        parser.error('steps must be positive')
    out = args.output or ROOT/'models'/time.strftime(f'sac_seed{args.seed}_%Y%m%d_%H%M%S')
    out.mkdir(parents=True, exist_ok=False)
    agent, rng = SAC(args.seed), np.random.default_rng(args.seed)
    metadata = {
        **vars(args), 'output': str(out), 'status': 'training',
        'observation_version': 'TOUCH_SAC_V1', 'algorithm': 'SAC',
        'hyperparameters': agent.settings.to_dict(),
        'python': platform.python_version(), 'torch': torch.__version__, 'numpy': np.__version__,
        'training_human': 'synthetic_ramp_via_Omni_URDF_FK_IK',
        'model': 'AUBO-i5 MoveIt kinematics, discrete whole-arm collision checks',
        'source_sha256': source_manifest(),
    }
    metadata_file = out/'metadata.json'
    metadata_file.write_text(json.dumps(metadata, indent=2))
    with AuboEnv(seed=args.seed, ablation=args.ablation) as env, (out/'training.jsonl').open('w') as log:
        observation = env.reset()
        episode_return, episodes = 0., 0
        for step in range(args.steps):
            # 先随机探索收集经验，再由高斯策略采样；评估才使用确定性均值。
            action = (rng.uniform(-1, 1, 1) if step < agent.settings.warmup_steps
                      else agent.act(observation))
            next_observation, reward, terminated, truncated, info = env.step(action)
            agent.add(observation, action, reward, next_observation, terminated)
            episode_return += reward
            observation = next_observation
            losses = agent.update() if step >= agent.settings.warmup_steps else {}
            if terminated or truncated:
                episodes += 1
                log.write(json.dumps({'step': step+1, 'episode': episodes,
                                      'return': episode_return, **info, **losses})+'\n')
                log.flush()
                observation, episode_return = env.reset(), 0.
            if (step+1) % 1000 == 0:
                print(f'step={step+1} episodes={episodes} {losses}', flush=True)
        # 这是网络权重快照；不含经验池和优化器，不能声称无损恢复训练。
        torch.save({'actor': agent.actor.state_dict(), 'q1': agent.q1.state_dict(),
                    'q2': agent.q2.state_dict(), 'seed': args.seed}, out/'checkpoint.pt')
        agent.actor.export(out/'actor.txt')
        metadata.update(status='trained_unvalidated', episodes=episodes)
        metadata_file.write_text(json.dumps(metadata, indent=2))
    print('Saved:', out, '; evaluate before use. No live controller changed.', flush=True)


if __name__ == '__main__':
    main()
