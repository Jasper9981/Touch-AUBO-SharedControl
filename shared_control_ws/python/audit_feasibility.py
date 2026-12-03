#!/usr/bin/env python3
"""诊断既有失败：近邻分支目标状态、有限权重搜索和构造性绕行证据。不是最优规划器。"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import ctypes as C
import csv
import hashlib
import json
from pathlib import Path
import time

import numpy as np
from environment import AuboEnv, ROOT


class AuditEnv(AuboEnv):
    def __init__(self):
        super().__init__(native_library=ROOT/'devel/lib/libshared_feasibility.so')
        ptr=C.c_void_p;array=C.POINTER(C.c_double)
        for name in ['fa_reason','fa_contacts']:
            getattr(self.lib,name).argtypes=[ptr];getattr(self.lib,name).restype=C.c_char_p
        for name in ['fa_snapshot','fa_restore','fa_orientation_error']:
            getattr(self.lib,name).argtypes=[ptr,array]
    def snapshot(self):
        result=np.zeros(28);self.call('fa_snapshot',self.pointer(result));return result
    def restore(self,state):self.call('fa_restore',self.pointer(state))
    def rotation_error(self):
        value=np.zeros(1);self.call('fa_orientation_error',self.pointer(value));return float(value[0])
    def native(self,target,alpha):
        self.set_target(target);stats=np.zeros(5);self.call('sc_step',float(alpha),.02,self.pointer(stats))
        return stats,self.lib.fa_reason(self.handle).decode()


def configure(env,scene,obstacles=True):
    env.reset(seed=scene['seed'],scenario={2:'single',3:'unseen'}[scene['experiment']])
    env.goal=np.array(scene['goal']);env.start=np.array(scene['start'])
    env.objects=np.asarray(scene['obstacles'] if obstacles else [],np.float64).reshape(-1,4)
    env.call('sc_obstacles',env.pointer(env.objects),len(env.objects))


def run_trial(env,scene,targets,alpha):
    configure(env,scene);reason='none';max_rotation=0
    for index,target in enumerate(targets):
        stats,reason=env.native(target,alpha)
        max_rotation=max(max_rotation,env.rotation_error())
        if stats[4]:break
        if index>=70 and np.linalg.norm(env.position()-env.goal)<.015:
            return {'success':True,'steps':index+1,'reason':'none','error':float(np.linalg.norm(env.position()-env.goal)),'max_orientation_error':max_rotation}
    return {'success':False,'steps':index+1,'reason':reason if stats[4] else 'timeout','error':float(np.linalg.norm(env.position()-env.goal)),'max_orientation_error':max_rotation}


def evaluate_scene(scene):
    result={'experiment':scene['experiment'],'seed':scene['seed']}
    with AuditEnv() as env:
        configure(env,scene)
        targets=[]
        for i in range(400):
            env.steps=i;targets.append(env.human_reference().copy())
        configure(env,scene,False)
        goal_blocked=False
        for step in range(500):
            stats,reason=env.native(env.goal,0)
            if stats[4]:goal_blocked=True;break
            if np.linalg.norm(env.position()-env.goal)<.002 and env.rotation_error()<.01:break
        error=float(np.linalg.norm(env.position()-env.goal))
        result.update(goal_tracking_without_world_success=not goal_blocked and error<.002,
                      goal_position_residual=error,goal_orientation_residual=env.rotation_error(),
                      goal_without_world_reason=reason)
        geometry=np.array(scene['obstacles'],np.float64).reshape(-1,4)
        # 这里只检验从初始状态直接跟随得到的近邻分支，不证明所有逆解分支不可行。
        env.lib.sc_obstacles(env.handle,env.pointer(geometry),len(geometry))
        result['nearby_branch_goal_contacts']=env.lib.fa_contacts(env.handle).decode()
        trials=[]
        for weight in [0,.25,.5,.75,1.]:
            trial=run_trial(env,scene,targets,weight);trial['weight']=weight;trials.append(trial)
        result['constant_trials']=trials
        result['any_constant_weight_success']=any(t['success'] for t in trials)

        # 特权短视搜索：读取将来的合成指令，不可当作可部署策略或数学最优上界。
        configure(env,scene);oracle_success=False
        for index,target in enumerate(targets):
            original=env.snapshot();best=None
            for alpha in [0,.5,1.]:
                env.restore(original);collision=False
                for look in range(index,min(index+10,len(targets))):
                    stats,reason=env.native(targets[look],alpha)
                    if stats[4]:collision=True;break
                cost=1000*collision+float(np.linalg.norm(env.position()-env.goal))+.004*alpha
                if best is None or cost<best[0]:best=(cost,alpha)
            env.restore(original);stats,reason=env.native(target,best[1])
            if stats[4]:break
            if index>=70 and np.linalg.norm(env.position()-env.goal)<.015:
                oracle_success=True;break
        result['privileged_short_horizon_success']=oracle_success
        result['privileged_short_horizon_reason']=reason if stats[4] else ('success' if oracle_success else 'timeout')

        # 有构造性成功才说明该模型任务可达；所有有限路径失败仍不证明不可达。
        path_evidence=[]
        chord=env.goal-np.array(scene['start'])
        for direction in [(0,0,1),(0,0,-1),(1,0,0),(-1,0,0),(1,0,1),(-1,0,1)]:
            if path_evidence:break
            for amplitude in [.08,.12,.16]:
                configure(env,scene);normal=np.array(direction,dtype=float);normal/=np.linalg.norm(normal)
                intermediate=env.start+.5*chord+amplitude*normal
                success=True;rotation_max=0;reason='none'
                for waypoint in [intermediate,env.goal]:
                    reached=False
                    for tick in range(300):
                        stats,reason=env.native(waypoint,0)
                        rotation_max=max(rotation_max,env.rotation_error())
                        if stats[4]:break
                        if np.linalg.norm(env.position()-waypoint)<.008 and env.rotation_error()<.02:
                            reached=True;break
                    if not reached:success=False;break
                if success:
                    path_evidence.append({'intermediate':intermediate.tolist(),'amplitude':amplitude,'max_orientation_error':rotation_max,'goal_residual':float(np.linalg.norm(env.position()-env.goal))})
                    break
        result['constructed_waypoint_success']=bool(path_evidence)
        result['constructed_path']=path_evidence
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'artifacts/feasibility_audit_v1')
    parser.add_argument('--limit',type=int,default=40)
    parser.add_argument('--jobs',type=int,default=3)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    source=ROOT/'artifacts/defense_pilot_v1/evaluation/baselines/scenes.json'
    scenes=[s for s in json.loads(source.read_text()) if s['experiment'] in [2,3]][:args.limit]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results=[]
        for result in pool.map(evaluate_scene,scenes):
            results.append(result)
            print('scene',result['experiment'],result['seed'],'goal contacts',result['nearby_branch_goal_contacts'],'constant',result['any_constant_weight_success'],'lookahead',result['privileged_short_horizon_success'],'waypoint',result['constructed_waypoint_success'],flush=True)
            (args.output/'cases.json').write_text(json.dumps(results,indent=2))
    summary=[]
    for exp in [2,3]:
        rows=[r for r in results if r['experiment']==exp]
        if rows:
            summary.append({'experiment':exp,'scenes':len(rows),**{key:sum(bool(r[key]) for r in rows) for key in ['goal_tracking_without_world_success','any_constant_weight_success','privileged_short_horizon_success','constructed_waypoint_success']},'nearby_branch_goal_collision':sum(r['nearby_branch_goal_contacts']!='clear' for r in rows)})
    data={'summary':summary,'source_scenes_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
          'limitations':['Finite search failure is not proof of infeasibility.','Nearby-branch goal collision is not a proof that all IK branches collide.','Short horizon search knows future commands and is not deployable or an optimal upper bound.','Constructed waypoints certify only the modeled robot and sampled geometry, not Omni reachability or physical safety.']}
    (args.output/'summary.json').write_text(json.dumps(data,indent=2));print(json.dumps(data,indent=2))


if __name__=='__main__':main()
