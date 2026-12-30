"""Frozen paired evaluation on new scenes. Inputs are regenerated in closed loop."""
import csv
import os
import sys
import time
import json
from pathlib import Path
from multiprocessing import Pool
import numpy as np
from devices import TOUCH_MODEL
import task
from task import scene,episode,describe,norm,unit,USERS,REACH,RADIUS,VMAX
from agent import Live, Policy, ARMS, load, N, write, TRAIN_ARMS

MAIN=[(u,4200000+i*300+j) for i,u in enumerate(USERS) for j in range(60)]
SHIFT=[(u,4300002+i*300+j) for i,u in enumerate(('turn','aim')) for j in range(60)]
FIXED=[(u,4400001+i*300+j) for i,u in enumerate(USERS) for j in range(60)]
DEVICES=[(u,k) for i,(u,k) in enumerate(MAIN) if i%60<15]
SHOW=('oh','local','td3','sup2','joint','joint2')
CHECK=TRAIN_ARMS+('mix_sup2','mix_joint2','mix_cancel')
OUT=Path('results')
CACHE=OUT/'raw'
CACHE.mkdir(exist_ok=True,parents=True)
WINDOWS=[(0,30),(40,60),(60,80),(90,101)]
BASE_HUMAN=task.simulate_user

def shifted(s,u,p,t,sub,biased=None):
    if u=='aim':
        return unit(s.goals[s.goal]+s.offset-p)
    if u=='turn':
        v=unit(s.goals[s.goal]-p)
        a=s.angles[t]
        c,h=np.cos(a),np.sin(a)
        return np.array([c*v[0]-h*v[1],c*v[1]+h*v[0]])
    return BASE_HUMAN(s,u,p,t,sub,biased)

def run(bc,policy,u,k,devices=False):
    s=scene(k)
    if u=='turn':
        s.angles=s.noise[:,0].copy()*.40
        for j in range(1,len(s.angles)):
            s.angles[j]=.85*s.angles[j-1]+np.sqrt(1-.85**2)*s.angles[j]
    policy.reset()
    previous=task.simulate_user
    try:
        task.simulate_user=shifted
        ep=episode(bc,s,u,policy,devices=devices)
    finally:
        task.simulate_user=previous
    ep['estimate']=np.array(policy.pred)
    return s,ep

def assess(s,ep):
    r=describe(ep,s.goal)
    d=np.diff(ep['p'],axis=0)[-10:]
    v=unit(d)
    rev=np.sum(v[1:]*v[:-1],axis=1)<-.9
    target=np.eye(3)[s.goal]
    p=ep['estimate']
    h=norm(ep['h']-ep['cmd'])
    r.update(wrong=int(r['end']=='wrong_target'),timeout=int(r['end']=='timeout'),
             error_mm=1000*norm(s.goals[s.goal]-ep['p'][-1]),
             reverse=np.mean(rev),oscillation=int(rev.sum()>=7),
             tail_net_mm=norm(d.sum(0))*1000,
             early=np.mean(p[:10].argmax(1)==s.goal),
             early_brier=np.mean(((p[:10]-target)**2).sum(1)),
             last_hit=float(np.mean(p[-10:].argmax(1)==s.goal)),
             deviation=h.mean(),smooth=np.mean(norm(np.diff(ep['cmd'],axis=0))))
    grid=np.interp(np.arange(101),np.linspace(0,100,len(h)),norm(ep['auto']-ep['cmd'])-h)
    ds=np.array([grid[a:b].mean() for a,b in WINDOWS])
    r.update({f'D{i+1}':x for i,x in enumerate(ds)})
    r['all_four']=int(np.all(ds*[1,-1,1,-1]>0))
    return r

def job(work):
    name,seed=work
    model=name.split('_')[-1]
    bc=Policy()
    policy=Live(load(model,seed),name.startswith('mix_'))
    rows=[]
    for group,panel in [('main',MAIN),('shift',SHIFT)]:
        for u,k in panel:
            s,ep=run(bc,policy,u,k)
            rows.append(dict(method=name,seed=seed,panel=group,user=u,scene=k,goal=s.goal,**assess(s,ep)))
    write(CACHE/f'{name}_{seed:02}.csv',rows)
    print('ok',name,seed,len(rows),flush=True)

def common(groups=('local','sup','sup2','joint','joint2')):
    bc=Policy()
    states=[]
    truth=[]
    for u,k in FIXED:
        s=scene(k)
        states.append(episode(bc,s,u)['state'][:10])
        truth.append(s.goal)
    states=np.stack(states)
    goal=np.array(truth)[:,None]
    rows=[]
    # All fixed-prior methods share a single estimate, so evaluate once.
    for name in groups:
        for seed in range(N if name!='local' else 1):
            pi=Live(load(name,seed))
            ps=[]
            for seq in states:
                pi.reset()
                for x in seq:
                    pi(x)
                ps.append(pi.pred)
            p=np.stack(ps)
            for j,(u,k) in enumerate(FIXED):
                tgt=truth[j]
                rows.append(dict(method=name,seed=seed,user=u,scene=k,goal=tgt,
                                 accuracy=(p[j].argmax(1)==tgt).mean(),
                                 brier=np.sum((p[j]-np.eye(3)[tgt])**2,axis=-1).mean(),
                                 nll=-np.log(np.maximum(p[j,:,tgt],1.e-12)).mean()))
    write(OUT/'common.csv',rows)

def devices(name, cases=None, model_seed=0):
    bc=Policy()
    agent=Live(load(name,model_seed))
    rows=[]
    trials=[]
    for u,k in (DEVICES if cases is None else cases):
        s,ep=run(bc,agent,u,k,True)
        _,flat=run(bc,agent,u,k)
        row=assess(s,ep)
        match=(ep['end']==flat['end'] and len(ep['cmd'])==len(flat['cmd']) and
               bool(row['collision'])==bool(flat['gap'].min()<=0))
        rows.append(dict(method=name,seed=model_seed,user=u,scene=k,goal=s.goal,**row,
            match=int(match),max_delta_mm=1000*norm(flat['p']-ep['p']).max() if match else np.nan))
        item=dict(touch_model=TOUCH_MODEL,method=name,user=u,seed=k,goal=s.goal,goals=s.goals.tolist(),obstacle=s.obstacle.tolist(),
                  reach=REACH,radius=RADIUS,success=bool(row['success']),collision=bool(row['collision']),end=ep['end'])
        for key in ['p','q','touch_q','belief','estimate','reanchor','h','auto','cmd','multi','gap','env','agree','outside']:
            item[key]=(ep[key]*VMAX if key in ('h','auto','cmd') else ep[key]).tolist()
        trials.append(item)
    return rows,trials

def device_panel():
    with Pool(min(6,int(os.environ.get('WORKERS',6)))) as pool:
        res=pool.map(devices,SHOW)
    rows=[x for y,_ in res for x in y]
    write(OUT/'devices.csv',rows)
    (OUT/'replay.json').write_text(json.dumps([x for _,y in res for x in y],allow_nan=False,separators=(',',':')))
    print('same terminations',sum(r['match'] for r in rows),len(rows))

def all_runs(wait):
    jobs=[(n,i) for i in range(N) for n in CHECK]
    with Pool(int(os.environ.get('WORKERS',9))) as pool:
        pending=[]
        for n,i in jobs:
            if wait:
                ready=CACHE/f'{n}_{i:02}.csv'
                if ready.exists():
                    with ready.open(encoding='utf-8-sig') as f:
                        records=list(csv.DictReader(f))
                    if len(records)==360 and all(r['method']==n and int(r['seed'])==i for r in records):
                        continue
                model=n.split('_')[-1]
                start=time.monotonic()
                while not Path(f'runs/{model}_{i:02}.csv').exists():
                    if time.monotonic()-start>900:
                        raise TimeoutError((n,i))
                    time.sleep(2)
            pending.append(pool.apply_async(job,((n,i),)))
        for result in pending:
            result.get()
    rows=[]
    for n,i in jobs:
        with (CACHE/f'{n}_{i:02}.csv').open(encoding='utf-8-sig') as f:
            rows.extend(csv.DictReader(f))
    write(OUT/'episodes.csv',rows)
if __name__=='__main__':
    mode=sys.argv[1] if len(sys.argv)>1 else 'full'
    if mode in ('full','wait','all'):
        all_runs(mode=='wait')
    if mode in ('full','device'):
        device_panel()
    if mode in ('full','common'):
        common()
