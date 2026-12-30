"""Imitate optimized paths in a local task frame. All X,Y values are in metres."""
import json
import time
from pathlib import Path
import numpy as np
import torch
from torch import nn

DT = 0.10
STEP = 0.012
VMAX = STEP/DT


def frame(p,g,obs):
    """Use the goal bearing and its normal facing the obstacle for reflection symmetry."""
    dx = g-p
    d = np.sqrt((dx*dx).sum(-1)).clip(1e-8)
    e = dx / d[...,None]
    n = np.stack((-e[...,1],e[...,0]),axis=-1)
    offset = obs-p
    u = (offset*e).sum(-1)
    v = (offset*n).sum(-1)
    n = np.where((v>=0)[...,None],n,-n)
    v = abs(v)
    r = np.sqrt(u*u + v*v)
    closest = np.sqrt((u-u.clip(0,d))**2 + v*v)
    x = np.stack((d/.5, u/.25, v/.18, r/.2, closest/.12,
                  (r-.07)/.06, (v-.07)/.06, u/r.clip(1e-8)),axis=-1)
    return x.clip(-3,3).astype('f'),e,n,d


def new_net():
    return nn.Sequential(nn.Linear(8,64),nn.ReLU(),nn.Linear(64,64),nn.ReLU(),
                         nn.Linear(64,32),nn.ReLU(),nn.Linear(32,2))


class Policy:
    """Numpy forward pass for small batches. Output actions are fractions of VMAX."""
    def __init__(self,name='runs/bc.pt'):
        state=torch.load(name,map_location='cpu',weights_only=True)
        self.layers=[(state[f'{i}.weight'].numpy().T,state[f'{i}.bias'].numpy()) for i in range(0,8,2)]

    def __call__(self,p,g,obs):
        y,e,n,d=frame(p,g,obs)
        for i,(w,b) in enumerate(self.layers):
            y=y@w+b
            if i!=3:
                np.maximum(y,0,out=y)
        a=e*y[...,0:1]+n*y[...,1:2]
        mag=np.sqrt((a*a).sum(-1))
        return a*(np.minimum(1,d/STEP)/np.maximum(mag,1.0))[...,None]


def train_bc(epochs=16):
    torch.manual_seed(402)
    torch.set_num_threads(2)
    start=time.time()
    with np.load('data/expert.npz') as z:
        p,g,o,a,t=(z[k] for k in ('p','g','obs','a','traj'))
    x,e,n,d=frame(p,g,o)
    y=(np.stack(((e*a).sum(-1),(n*a).sum(-1)),axis=-1)/STEP).astype('f')
    # Hold out entire trajectories (one in twenty), never individual rows.
    hold=(t.reshape(-1)%20==0)
    model=new_net()
    x,y=torch.from_numpy(x),torch.from_numpy(y)
    xv,yv=x[hold],y[hold]
    x,y=x[~hold],y[~hold]
    opt=torch.optim.Adam(model.parameters(),lr=.003)
    best=float('inf')
    for epoch in range(epochs):
        model.train()
        for idx in torch.randperm(len(x)).split(2048):
            loss=nn.functional.mse_loss(model(x[idx]),y[idx])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
        if epoch in (7,12):
            opt.param_groups[0]['lr']*=.3
        with torch.no_grad():
            model.eval()
            err=torch.norm((model(xv)-yv),dim=-1)*STEP*1000
            mean=float(err.mean())
            if mean<best:
                best=mean
                torch.save(model.state_dict(),'runs/bc.pt')
                stat=dict(n_train=len(x),n_validation=len(xv),n_traj=len(np.unique(t)),epoch=epoch+1,
                          validation_mean_step_error_mm=best,validation_p95_step_error_mm=float(torch.quantile(err,.95)))
                Path('runs/bc.json').write_text(json.dumps(stat,indent=2))
        print(f'BC {epoch+1:2d} held-out mean step error {mean:.3f} mm | {time.time()-start:.1f} s')


if __name__=='__main__':
    train_bc()
