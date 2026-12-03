#!/usr/bin/env python3
"""训练 SAC 权重；默认不覆盖其他模型。短训只用于验证链路，不代表策略有效。"""
import argparse,json,time,hashlib,subprocess,platform
from pathlib import Path
import numpy as np
import torch
from environment import AuboEnv,ROOT
from sac import SAC

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--steps',type=int,default=100000)
    p.add_argument('--seed',type=int,default=0);p.add_argument('--output',type=Path)
    p.add_argument('--ablation',choices=['none','no_intent','no_smooth'],default='none');args=p.parse_args()
    if args.steps<1:p.error('steps must be positive')
    out=args.output or ROOT/'models'/time.strftime(f'sac_seed{args.seed}_%Y%m%d_%H%M%S')
    out.mkdir(parents=True,exist_ok=False)
    agent=SAC(args.seed);rng=np.random.default_rng(args.seed)
    config=vars(args).copy();config['output']=str(out);config['status']='training';config['observation_version']='TOUCH_SAC_V1';config['hyperparameters']=agent.settings.to_dict();config['python']=platform.python_version();config['torch']=torch.__version__;config['numpy']=np.__version__;config['algorithm']='SAC';config['training_human']='synthetic_ramp_via_Omni_URDF_FK_IK';config['model']='AUBO-i5 MoveIt kinematics, discrete whole-arm collision checks'
    config['source_sha256']={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [ROOT/'python/environment.py',ROOT/'python/sac.py',ROOT/'python/settings.py',ROOT/'python/train.py',ROOT/'src/touch_aubo_shared/src/offline_env.cpp',ROOT/'src/touch_aubo_shared/include/touch_aubo_shared/control.h',ROOT/'devel/lib/libshared_env.so',ROOT/'models/aubo_i5.urdf',ROOT/'src/omni_description/urdf/omni.urdf']}
    (out/'metadata.json').write_text(json.dumps(config,indent=2))
    with AuboEnv(seed=args.seed,ablation=args.ablation) as env,open(out/'training.jsonl','w') as log:
        obs=env.reset();episode_return=0.;episodes=0
        for step in range(args.steps):
            action=rng.uniform(-1,1,1) if step<agent.settings.warmup_steps else agent.act(obs)
            next_obs,reward,terminated,truncated,info=env.step(action)
            agent.add(obs,action,reward,next_obs,terminated);episode_return+=reward;obs=next_obs
            losses=agent.update() if step>=agent.settings.warmup_steps else {}
            if terminated or truncated:
                episodes+=1;log.write(json.dumps({'step':step+1,'episode':episodes,'return':episode_return,**info,**losses})+'\n');log.flush()
                obs=env.reset();episode_return=0
            if (step+1)%1000==0:print(f'step={step+1} episodes={episodes} {losses}',flush=True)
        torch.save({'actor':agent.actor.state_dict(),'q1':agent.q1.state_dict(),'q2':agent.q2.state_dict(),'seed':args.seed},out/'checkpoint.pt')
        agent.actor.export(out/'actor.txt')
        config['status']='trained_unvalidated';config['episodes']=episodes
        (out/'metadata.json').write_text(json.dumps(config,indent=2))
    print('Saved:',out,'; evaluate before use. No live controller changed.',flush=True)
if __name__=='__main__':main()
