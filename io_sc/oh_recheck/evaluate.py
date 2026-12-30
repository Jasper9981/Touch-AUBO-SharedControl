"""Independent closed-loop tests. Execution is CPU-only and purely numerical."""
from common import *
from multiprocessing import Pool
import csv
from itertools import product
import torch
out=ROOT/'results'/'rollouts'
out.mkdir(parents=True,exist_ok=True)
START={'validation':27543000,'test':27546000,'before':4200000}
N={'validation':15,'test':60,'before':60}
OLD=('oh','ohenv','cancel','local','td3')
FRESH=('env','belief','scaled')
def magnitude_control(bc,p,g,o):
    a=no_guide(bc,p,g,o)
    return task.unit(a) if task.norm(p-o)<.139 else a
class Manual:
    # Match v4/auxiliary.py, including the float32 observation conversion.
    def reset(self):pass
    def __call__(self,state):return state[-2:]
def model(profile,name,seed):
    if name=='dc':return Manual()
    if profile in FRESH:
        agent.RUN=ROOT/'runs'/profile
    else:
        agent.RUN=V4/'runs'
    # The saved state contains both the frozen head and the actor.
    if name in ['oh','ohenv','cancel']:
        return agent.Live(agent.load(name,seed))
    net=torch.nn.Module()
    net.name=name
    net.head=agent.old.head_net()
    net.actor=agent.old.actor_net()
    net.load_state_dict(torch.load(agent.RUN/f'{name}_{seed:02}.pt',map_location='cpu',weights_only=True))
    return agent.Live(net.eval())
def one(bc,pol,u,k):
    s=task.scene(k)
    if pol is not None:pol.reset()
    ep=task.episode(bc,s,u,pol)
    r=task.describe(ep,s.goal)
    d=task.norm(ep['auto']-ep['cmd'])-task.norm(ep['h']-ep['cmd'])
    grid=np.interp(np.arange(101),np.linspace(0,100,len(d)),d)
    ds=[grid[a:b].mean() for a,b in [(0,30),(40,60),(60,80),(90,101)]]
    gap=ep['gap']
    contact_steps=int(np.sum(gap<=0))
    assert r['env_return']==10*r['success']-10*contact_steps-2*r['boundary_steps']
    assert r['collision']==(r['min_gap_mm']<=0)
    dp=task.unit(np.diff(ep['p'],axis=0)[-10:])
    rev=(dp[1:]*dp[:-1]).sum(-1)<-.9
    h=ep['h'];v=ep['cmd']
    valid=(task.norm(h)>1e-8)&(task.norm(v)>1e-8)
    cosine=(1-(task.unit(h)*task.unit(v)).sum(-1))[valid]
    trace=dict(deviation=task.norm(h-v).mean(),cosine=cosine.mean() if len(cosine) else '',cosine_n=len(cosine),
               reverse=rev.mean(),wrong=int(r['end']=='wrong_target'),timeout=int(r['end']=='timeout'),
               contact_steps=contact_steps,all_four=int(np.all(np.array(ds)*[1,-1,1,-1]>0)))
    trace.update({f'D{i}':d for i,d in enumerate(ds,1)})
    return dict(user=u,scene=k,goal=s.goal,**r,**trace)
def job(z):
    profile,name,seed=z
    dest=out/f'{profile}_{name}_{seed:02}.csv'
    if dest.exists():return
    setup('without' if profile=='amplitude' else profile)
    if profile=='amplitude':task.approaches=magnitude_control
    bc=Policy()
    pol=model(profile,name,seed)
    parts=['test']
    if name in ['oh','ohenv'] and profile not in ['without','amplitude']:parts=['validation','test']
    rows=[]
    for part in parts:
        for i,u in enumerate(task.USERS):
            for j in range(N[part]):
                k=START[part]+300*i+j
                rows.append(dict(profile=profile,method=name,seed=seed,part=part,index=j,**one(bc,pol,u,k)))
    tmp=dest.with_suffix('.part')
    agent.write(tmp,rows)
    tmp.replace(dest)
    print('ok',dest.stem,len(rows),flush=True)
def jobs(run):
    if run=='frozen':
        return [(p,'dc',-1) for p in ('v4','without','amplitude')]+[(p,m,i) for i in range(12) for m in OLD for p in ('v4','without')]+[('amplitude',m,i) for i in range(12) for m in ('oh','ohenv')]
    if run=='new':
        return [(p,'ohenv' if p=='env' else 'oh',i) for i in range(12) for p in FRESH]
    raise ValueError(run)
if __name__=='__main__':
    with Pool(int(sys.argv[2])) as pool:
        list(pool.imap_unordered(job,jobs(sys.argv[1])))
