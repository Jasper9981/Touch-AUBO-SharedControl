#!/usr/bin/env python3
"""固定同一主端直线输入做反事实对比：区分人工绕障、自主修正和保护停机。"""
import argparse,csv,hashlib,json,time
from pathlib import Path
import numpy as np
from environment import AuboEnv,ROOT,MasterModel
from control_axes import master_to_task

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',type=Path);parser.add_argument('--policy',type=Path)
    args=parser.parse_args();out=args.output or ROOT/'results'/time.strftime('attribution_%Y%m%d_%H%M%S');out.mkdir(parents=True,exist_ok=False)
    # 预先生成输入，方法运行期间不能更改它，不根据从臂状态调整主手。
    master=MasterModel(ROOT/'src/omni_description/urdf/omni.urdf');trace=[]
    for i in range(400):
        t=(i+1)*.02;actual=master.move(np.array([.16*min(1.,t/1.4),0,0]));trace.append([t,*actual])
    with open(out/'identical_master.csv','w') as f:
        w=csv.writer(f);w.writerow(['t','x','y','z']);w.writerows(trace)
    digest=hashlib.sha256((out/'identical_master.csv').read_bytes()).hexdigest();reports=[]
    for method in ['manual','fixed','rule']+(['sac'] if args.policy else []):
        with AuboEnv() as env:
            obs=env.reset(seed=0,scenario='none')
            objects=np.array([[*(env.start+np.array([0,.14,0])),.035]],np.float64)
            env.objects=objects;env.call('sc_obstacles',env.pointer(objects),1)
            final=np.array(trace[-1][1:]);env.goal=env.start+master_to_task(final)
            if method=='sac':env.load_actor(args.policy)
            obs=env.observation();rows=[]
            for index,(_,mx,my,mz) in enumerate(trace):
                target=env.start+master_to_task([mx,my,mz])
                action=env.predict_actor(obs) if method=='sac' else env.baseline(method,obs)
                obs,_,done,truncated,info=env.step(action,target=target)
                rows.append({'sample':index,'x':env.position()[0],'y':env.position()[1],'z':env.position()[2],**info})
                if done or truncated:break
            with open(out/(method+'.csv'),'w') as f:
                w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
            reports.append({'method':method,'input_sha256':digest,'samples_executed':len(rows),**info})
    result={'robot_start':env.start.tolist(),'same_input_sha256':digest,'input_source':'precomputed Omni FK straight motion; independent of robot state','obstacle_offset':[0,.14,0],'obstacle_radius':.035,'reports':reports,
            'interpretation':'Blocked is a rejected collision/limit candidate, not successful avoidance. Nonzero correction plus successful detour against the same straight input supports autonomous contribution in this scenario only.'}
    (out/'report.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));print('Saved:',out)
if __name__=='__main__':main()
