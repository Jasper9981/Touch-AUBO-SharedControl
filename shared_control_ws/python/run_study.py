#!/usr/bin/env python3
"""按固定协议复现训练→独立验证调参→配对测试→数据检查→出图，不覆盖已有结果。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

import yaml
from environment import ROOT


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--jobs',type=int,default=3,choices=[1,2,3])
    args=parser.parse_args()
    config=yaml.safe_load((ROOT/'configs/defense_pilot_v1.yaml').read_text())
    output=(args.output or ROOT/'artifacts'/time.strftime('defense_%Y%m%d_%H%M%S')).resolve()
    output.mkdir(parents=True,exist_ok=False)
    for folder in ['training','validation','evaluation','source']:(output/folder).mkdir()
    shutil.copy2(ROOT/'configs/defense_pilot_v1.yaml',output/'protocol.yaml')
    sources=['python/sac.py','python/settings.py','python/train.py','python/environment.py',
             'python/evaluate.py','python/make_report.py','python/run_study.py','python/validate_artifacts.py',
             'src/touch_aubo_shared/src/offline_env.cpp',
             'src/touch_aubo_shared/include/touch_aubo_shared/control.h',
             'src/touch_aubo_shared/scripts/master_model.py','models/aubo_i5.urdf']
    for source in sources:
        destination=output/'source'/source;destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(ROOT/source,destination)
    environment=os.environ.copy()
    for key in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']:environment[key]='1'

    def run(job):
        script,parameters,log=job
        print('Running:',script,*map(str,parameters),flush=True)
        with log.open('w') as stream:
            subprocess.run([sys.executable,str(ROOT/'python'/script),*map(str,parameters)],
                           cwd=ROOT,env=environment,stdout=stream,stderr=subprocess.STDOUT,check=True)

    def parallel(jobs):
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            list(pool.map(run,jobs))

    seeds=config['training_seeds'];steps=config['training_steps_per_seed']
    if seeds != [0,1,2]:raise ValueError('当前绘图模板使用固定训练种子0/1/2')
    parallel([('train.py',['--steps',steps,'--seed',seed,'--output',output/'training'/f'seed{seed}'],output/'training'/f'seed{seed}.log') for seed in seeds])
    grid=config['fixed_weight_grid']
    (output/'validation/selection_protocol.json').write_text(json.dumps(config,ensure_ascii=False,indent=2))
    parallel([('evaluate.py',['--episodes',config['validation_scenes_per_experiment'],
                             '--seed',config['validation_base_seed'],'--methods','fixed','--fixed-weight',weight,
                             '--output',output/'validation'/f'weight_{weight}'],output/'validation'/f'weight_{weight}.log') for weight in grid])
    scores=[]
    for weight in grid:
        data=json.loads((output/'validation'/f'weight_{weight}'/'summary.json').read_text())
        scores.append({'weight':weight,'score':sum(r['success_rate'] for r in data if r['experiment'] in [2,3])/2})
    selected=max(scores,key=lambda row:(row['score'],-row['weight']))['weight']
    (output/'validation/selection.json').write_text(json.dumps({'scores':scores,'selected_weight':selected},indent=2))
    common=['--episodes',config['evaluation_scenes_per_experiment'],'--seed',config['evaluation_base_seed'],'--save-traces']
    jobs=[('evaluate.py',[*common,'--methods','manual','fixed','rule','--output',output/'evaluation/baselines'],output/'evaluation/baselines.log'),
          ('evaluate.py',[*common,'--methods','fixed','--fixed-weight',selected,'--output',output/'evaluation/fixed_tuned'],output/'evaluation/fixed_tuned.log')]
    for seed in seeds:
        jobs.append(('evaluate.py',[*common,'--methods','sac','--policy',output/'training'/f'seed{seed}'/'actor.txt',
                                    '--output',output/'evaluation'/f'sac_seed{seed}'],output/'evaluation'/f'sac_seed{seed}.log'))
    parallel(jobs)
    run(('validate_artifacts.py',[output],output/'validation.log'))
    run(('make_report.py',[output],output/'report.log'))
    print('Completed:',output/'学习报告.html',flush=True)


if __name__=='__main__':main()
