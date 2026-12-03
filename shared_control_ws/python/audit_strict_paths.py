#!/usr/bin/env python3
"""补查低速参考绕行：姿态误差、时间、输入可达性均单独记录，不冒充学习策略。"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import numpy as np
from environment import ROOT
from audit_feasibility import AuditEnv,configure
from master_model import MasterModel
from control_axes import master_to_task, task_to_master


def inspect(scene):
    with AuditEnv() as env:
        paths=[];failures=[]
        for direction in [(0,0,1),(0,0,-1),(1,0,0),(-1,0,0),(1,0,1),(-1,0,1)]:
            if paths:break
            for amplitude in [.08,.12,.16]:
                configure(env,scene);normal=np.array(direction,dtype=float);normal/=np.linalg.norm(normal)
                middle=env.start+.5*(env.goal-env.start)+amplitude*normal
                steps=0;maximum_rotation=0;maximum_goal_radius=0;success=True;reason='none';record=[]
                for waypoint in [middle,env.goal]:
                    reached=False
                    for tick in range(500):
                        delta=waypoint-env.position();desired=env.position()+delta*min(1.,.01/max(np.linalg.norm(delta),1e-12))
                        stats,reason=env.native(desired,0);steps+=1
                        rotation=env.rotation_error();maximum_rotation=max(maximum_rotation,rotation)
                        maximum_goal_radius=max(maximum_goal_radius,float(np.linalg.norm(desired-env.start)))
                        record.append([steps*.02,*env.position(),*desired,rotation])
                        if stats[4] or rotation>.02:break
                        if np.linalg.norm(env.position()-waypoint)<.008:
                            reached=True;break
                    if not reached:success=False;break
                if success:
                    # 另检验相同控制目标经主端IK后的可实现程度；不悄悄把理想路径当成人工可达路径。
                    master=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf');errors=[]
                    for row in record[::5]:
                        desired=np.array(row[4:7])-env.start;command=task_to_master(desired)
                        actual=master.move(command);mapped=master_to_task(actual)
                        errors.append(float(np.linalg.norm(mapped-desired)))
                    paths.append({'intermediate':middle.tolist(),'seconds':steps*.02,'max_orientation_error':maximum_rotation,
                                  'max_session_target_radius':maximum_goal_radius,'max_master_mapping_error':max(errors),
                                  'final_position_error':float(np.linalg.norm(env.position()-env.goal)),'trajectory':record})
                    break
                failures.append(reason if stats[4] else ('orientation_tolerance' if maximum_rotation>.02 else 'timeout'))
        return {'experiment':scene['experiment'],'seed':scene['seed'],'success':bool(paths),'path':paths,'failed_attempts':failures,
                'path_and_master_compatible':bool(paths and paths[0]['max_master_mapping_error']<.005 and paths[0]['max_session_target_radius']<=.25)}


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--jobs',type=int,default=3);args=parser.parse_args()
    output=ROOT/'artifacts/feasibility_audit_v1';output.mkdir(parents=True,exist_ok=True)
    scenes=[s for s in json.loads((ROOT/'artifacts/defense_pilot_v1/evaluation/baselines/scenes.json').read_text()) if s['experiment'] in [2,3]]
    results=[]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for result in pool.map(inspect,scenes):
            results.append(result);print('strict',result['experiment'],result['seed'],result['success'],result['path_and_master_compatible'],flush=True)
            (output/'strict_paths.json').write_text(json.dumps(results,indent=2))
    summaries=[]
    for experiment in [2,3]:
        rows=[r for r in results if r['experiment']==experiment]
        summaries.append({'experiment':experiment,'cases':len(rows),'strict_sampled_path_success':sum(r['success'] for r in rows),
                          'path_and_master_compatible':sum(r['path_and_master_compatible'] for r in rows),
                          'path_within_original_8_seconds':sum(r['success'] and r['path'][0]['seconds']<=8 for r in rows)})
    (output/'strict_summary.json').write_text(json.dumps({'summary':summaries,'orientation_limit_rad':.02,'max_time_seconds':20,
      'interpretation':'Low-speed constructive evidence with sampled checks, not a global planner, a proof of infeasibility, or a matched-speed comparison.'},indent=2))
    print(json.dumps(summaries,indent=2))


if __name__=='__main__':main()
