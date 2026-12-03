#!/usr/bin/env python3
"""验证数据完整性、配对输入、速度证据及已训练策略部署一致性，不筛掉失败。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import torch
import yaml

from environment import AuboEnv
from sac import Actor


def read_csv(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args=parser.parse_args();root=args.run.resolve()
    config=yaml.safe_load((root/'protocol.yaml').read_text())
    runs=['baselines','fixed_tuned','sac_seed0','sac_seed1','sac_seed2']
    counts={};trace_count=0
    reference=json.loads((root/'evaluation/baselines/scenes.json').read_text())
    for name in runs:
        directory=root/'evaluation'/name
        data=read_csv(directory/'episodes.csv');counts[name]=len(data)
        assert json.loads((directory/'scenes.json').read_text())==reference,'Paired scenes differ'
        for path in sorted((directory/'traces').glob('*.csv')):
            rows=read_csv(path);trace_count+=1
            numeric_keys=['x','y','z','alpha','correction','time','tip_clearance']
            assert np.isfinite([[float(row[k]) for k in numeric_keys] for row in rows]).all()
            assert all(0<=float(row['alpha'])<=1 for row in rows)
            for row in rows:
                correction=np.linalg.norm([float(row['mixed_v'+a])-float(row['human_v'+a]) for a in 'xyz'])
                assert abs(correction-float(row['correction']))<1e-8,'Attribution vector mismatch'
        # 每一方法的原始目标前缀必须与最长已保存目标前缀相同；不能依照从臂反馈改人工路线。
    for scene in reference:
        exp,seed=scene['experiment'],scene['seed'];trajectories=[]
        for name in runs:
            methods=['manual','fixed','rule'] if name=='baselines' else ['fixed' if name=='fixed_tuned' else 'sac']
            for method in methods:
                rows=read_csv(root/'evaluation'/name/'traces'/f'exp{exp}_{seed}_{method}.csv')
                trajectories.append(np.array([[float(row['target_'+a]) for a in 'xyz'] for row in rows]))
        longest=max(trajectories,key=len)
        for trajectory in trajectories:np.testing.assert_allclose(trajectory,longest[:len(trajectory)],atol=1e-12,rtol=0)
    expected_rollouts=3*config['evaluation_scenes_per_experiment']*(4+len(config['training_seeds']))
    assert sum(counts.values())==expected_rollouts and trace_count==expected_rollouts,(counts,trace_count)
    validation_count=sum(len(read_csv(p)) for p in (root/'validation').glob('weight_*/episodes.csv'))
    assert validation_count==len(config['fixed_weight_grid'])*3*config['validation_scenes_per_experiment']
    rng=np.random.default_rng(100)
    with AuboEnv() as env:
        for seed in range(3):
            directory=root/'training'/f'seed{seed}'
            actor=Actor();actor.load_state_dict(torch.load(directory/'checkpoint.pt',map_location='cpu',weights_only=True)['actor']);actor.eval()
            env.load_actor(directory/'actor.txt')
            for _ in range(30):
                observation=rng.normal(size=44).astype(np.float32)
                with torch.no_grad():expected=actor(torch.from_numpy(observation)[None],True)[0].item()
                assert abs(env.predict_actor(observation)-expected)<2e-6
    result={'status':'passed','evaluation_rollouts':expected_rollouts,'validation_rollouts':validation_count,'trace_files':trace_count,
            'checks':['finite metrics','bounded weights','correction equals mixed minus human',
                      'identical scene geometry and goals','identical human target prefixes',
                      'three trained actors agree between PyTorch and C++ within 2e-6'],
            'scope':'Does not prove continuous collision safety, statistical superiority or human-subject validity.'}
    (root/'data_checks.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))


if __name__=='__main__':main()
