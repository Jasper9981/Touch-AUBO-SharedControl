"""Paired DDPG / TD3 learners with an optional causal goal distribution.

Only policy updates train the estimated intent. No learned prediction is used
to label rewards. Replay contains pre-network inputs with history, not cached
outputs of a trainable network.
"""
from pathlib import Path
from copy import deepcopy
import csv
import time
import sys
import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
import base.learn as old
import base.strict.learn as direct
from policy import Policy
from task import episode, scene, USERS, HORIZON, describe, peak_score, norm
from base.learn import mlp, bound, forward_numpy, GAMMA, BATCH, TAU

torch.set_num_threads(1)
LEGACY=('oh','local','td3')
ARMS=('oh','local','td3','prior','prior2','sup','sup2','joint','joint2')
FOLLOW={'cancel':'joint2','mean':'joint2','cancel1':'joint','cancelS':'sup2','compact':'sup'}
ENV_ONLY={'ohenv':'oh','localenv':'local'}
TRAIN_ARMS=ARMS+tuple(FOLLOW)+tuple(ENV_ONLY)
RUN=Path('runs')

def cancellation(positions):
    from policy import STEP
    v=np.diff(positions,axis=0)/STEP
    d=norm(v)
    c=.5*(d[1:]+d[:-1]-norm(v[1:]+v[:-1]))
    return np.r_[0.,np.clip(c,0,1)].astype('f')

def recovery_loss(x,goal,basis,a,weight,uniform=False):
    # Detached weights and targets only. Historical labels are never actor inputs.
    candidates=x[:,24:30].reshape(-1,3,2)
    target=candidates[torch.arange(len(x)),goal[:,0].long()]
    err=(a-rotate(basis,target)).square().sum(1)
    w=weight.square()
    return .5*((w.mean() if uniform else w)*err).mean()

N=12
T=200
D=3*8+6+2+3+3  # candidate history, candidate actions, h, context, prior
AUX=.1

def evidence(s,trace=None):
    """Three exchangeable candidates. Current observation plus two past timescales."""
    candidates=s[:6].reshape(3,2)
    h=s[-2:]
    b=s[6:9]
    d=s[11:14]
    # Neither order nor true target index is a feature.
    gap=norm(candidates-h)
    now=np.stack([gap,candidates@h,b],axis=1)
    if trace is None:
        fast,slow,prev=now,now,h
    else:
        f,l,prev=trace
        fast=.6*f+.4*now
        slow=.94*l+.06*now
    features=np.column_stack((now,d,fast[:,0],slow))
    peak=(peak_score(candidates,b)-.91)*5
    obs=np.concatenate((features.ravel(),s[:6],h,[peak,d.min(),norm(h-prev)],b)).astype('f')
    return obs,(fast,slow,h)

class Model(nn.Module):
    def __init__(self,name):
        super().__init__()
        self.name=name
        self.classify=name.startswith(('sup','joint'))
        if name in LEGACY:
            impl=direct if name=='oh' else old
            root='base/strict/runs' if name=='oh' else 'base/runs'
            self.head,self.actor=impl.load(Path(root)/'pre.pt')
        else:
            self.actor=mlp(7,16,16,16,2)
            with torch.no_grad():
                self.actor[-1].weight.zero_()
                self.actor[-1].bias.copy_(torch.tensor([1.,0.]))
            if self.classify:
                self.infer=mlp(8,16,16,1)

    def forward(self,x):
        if self.name in LEGACY:
            q=self.actor(x)
            if self.name!='oh':
                q=old.decode(x,q)
            return x,bound(q),None,None
        prior=x[:,-3:]
        logits=None
        if self.classify:
            logits=self.infer(x[:,:24].reshape(-1,3,8)).squeeze(2)
            p=logits.softmax(1)
            if self.name.startswith('sup'):
                p=p.detach()
        else:
            p=prior
        m=(x[:,24:30].reshape(-1,3,2)*p[:,:,None]).sum(1)
        h=x[:,30:32]
        # Critic coordinates are tied to the user direction. The lateral axis
        # is oriented toward the consensus. Rotation of stored actions is redone
        # on every update. No gradient through choice of axis sign.
        speed=h.norm(dim=1,keepdim=True)
        e=h/speed.clamp_min(1e-7)
        y=torch.stack((-e[:,1],e[:,0]),1)
        my=(y*m).sum(1,keepdim=True)
        side=torch.where(my>=0,y,-y)
        basis=torch.stack([e,side],1)
        mx=(m*e).sum(1,keepdim=True)
        z=torch.cat((speed,mx,my.abs(),x[:,32:35],1.-p.max(1,keepdim=True).values),1)
        w=self.actor(z)
        cmd=torch.cat((w[:,:1]*mx+w[:,1:]*speed,w[:,:1]*my.abs()),1)
        return z,bound(cmd),basis,logits

class Live:
    """Fast NumPy policy for interacting with the simulator between updates."""
    def __init__(self,model,mixture_only=False):
        self.net=model
        self.name=model.name
        self.mix=mixture_only
        if self.name in LEGACY:
            self.head=forward_numpy(model.head)
            self.policy=(direct if self.name=='oh' else old).controller(model.head,model.actor)
        else:
            self.body=forward_numpy(model.actor)
            if model.classify:
                self.score=forward_numpy(model.infer)
        self.reset()

    def reset(self):
        self.trace=None
        self.obs=[]
        self.pred=[]

    def __call__(self,s):
        if self.name in LEGACY:
            self.pred.append(s[6:9])
            return self.policy(s)
        x,self.trace=evidence(s,self.trace)
        self.obs.append(x)
        if self.net.classify:
            logits=self.score(x[:24].reshape(3,8))[:,0]
            p=np.exp(logits-logits.max())
            p=p/p.sum()
        else:
            p=x[-3:]
        self.pred.append(p)
        m=p@x[24:30].reshape(3,2)
        if norm(x[30:32])<=1.e-8:
            return np.zeros(2,dtype=x.dtype)
        if self.mix:
            return m
        h=x[30:32]
        speed=norm(h)
        e=h/max(speed,1.e-7)
        z=np.array([speed,e@m,abs(e[0]*m[1]-e[1]*m[0]),*x[32:35],1-p.max()],dtype='f')
        w=self.body(z)
        a=w[0]*m+w[1]*h
        return a/max(1.,norm(a))

    def stored(self,ep):
        if self.name not in LEGACY:
            return np.array(self.obs),ep['cmd']
        s=ep['state']
        r=self.head(s[:,:15])
        if self.name=='oh':
            return np.column_stack((r,s[:,-2:])),ep['cmd']
        z,b=old.encode(s,r)
        return z,(b@ep['cmd'][...,None])[...,0]

class Value(nn.Module):
    def __init__(self,name):
        super().__init__()
        width=88 if name.endswith('2') else 128
        multi=name.endswith('2') or name=='td3'
        n=6 if name in LEGACY else 9
        self.qs=nn.ModuleList(mlp(n,width,width,1) for _ in range(2 if multi else 1))

    def forward(self,z,a):
        sa=torch.cat([z,a],1)
        return torch.cat([q(sa) for q in self.qs],1)

def rotate(basis,u):
    return u if basis is None else torch.bmm(basis,u[:,:,None])[:,:,0]

class Train:
    def __init__(self,name,seed):
        self.name=name
        self.regularizer=name if name in FOLLOW else None
        if self.regularizer:
            self.cancels=torch.empty(T*HORIZON)
        self.env_only=name in ENV_ONLY
        name=ENV_ONLY.get(name,FOLLOW.get(name,name))
        self.split=name.endswith('2')
        self.twin=name=='td3'
        torch.manual_seed(6110+seed)
        self.net=Model(name)
        self.live=Live(self.net)
        torch.manual_seed(7110+seed)
        self.value=Value(name)
        self.target=deepcopy(self.net).requires_grad_(False)
        self.future=deepcopy(self.value).requires_grad_(False)
        params=[{'params':self.net.actor.parameters(),'lr':.0001}]
        if self.net.classify:
            params.append({'params':self.net.infer.parameters(),'lr':.0005})
        self.opt=torch.optim.Adam(params)
        self.optq=torch.optim.Adam(self.value.parameters(),lr=.001)
        self.dim=4 if name in LEGACY else D
        self.data=torch.empty((T*HORIZON,2*self.dim+6))
        self.size=self.updates=0
        self.gen=torch.Generator().manual_seed(9210+seed)

    def store(self,ep,goal):
        x,u=self.live.stored(ep)
        r=np.column_stack((ep['env'],ep['agree']))/10
        if self.env_only:
            r[:,1]=0.
        n=len(x)
        a=self.data[self.size:self.size+n].numpy()
        a[:,:self.dim]=x
        a[:,self.dim:self.dim+2]=u
        a[:,self.dim+2:self.dim+4]=r
        a[:,self.dim+4]=goal
        a[:,self.dim+5]=GAMMA
        a[-1,self.dim+5]=0.
        a[:-1,-self.dim:]=x[1:]
        a[-1,-self.dim:]=x[-1]
        if self.regularizer:
            self.cancels[self.size:self.size+n]=torch.from_numpy(cancellation(ep['p']))
        self.size+=n

    def step(self):
        idx=torch.randint(self.size,(BATCH,),generator=self.gen)
        x,act,r,g,discount,nxt=self.data[idx].split([self.dim,2,2,1,1,self.dim],dim=1)
        if not self.split:
            r=r.sum(1,keepdim=True)
        with torch.no_grad():
            ns,na,_,_=self.target(nxt)
            if self.twin:
                na=bound(na+(.2*torch.randn_like(na)).clamp(-.5,.5))
            q=self.future(ns,na)
            if self.twin:
                q=q.min(1,keepdim=True).values
            target=r+discount*q
        z,a,basis,logits=self.net(x)
        # Stop the critic from changing the feature or coordinate system.
        z=z.detach()
        pred=self.value(z,rotate(basis,act))
        loss=(pred-target).square().sum(1).mean()
        self.optq.zero_grad(set_to_none=True)
        loss.backward()
        self.optq.step()
        self.updates+=1
        if self.twin and self.updates%2:
            return
        self.value.requires_grad_(False)
        estimate=self.value(z,a)
        objective=-estimate[:,0].mean() if self.twin else -estimate.sum(1).mean()
        if logits is not None:
            objective=objective+AUX*F.cross_entropy(logits,g[:,0].long())
        if self.regularizer:
            objective=objective+recovery_loss(x,g,basis,a,self.cancels[idx],self.regularizer=='mean')
        self.opt.zero_grad(set_to_none=True)
        objective.backward()
        self.opt.step()
        self.value.requires_grad_(True)
        with torch.no_grad():
            for source,target in [(self.net,self.target),(self.value,self.future)]:
                for src,tgt in zip(source.parameters(),target.parameters()):
                    tgt.lerp_(src,TAU)

def train(name,seed):
    start=time.monotonic()
    bc=Policy()
    t=Train(name,seed)
    rng=np.random.default_rng(87110+seed)
    modes=rng.permutation(np.tile(USERS,T//4))
    rows=[]
    for i,user in enumerate(modes):
        s=scene(1100001+seed*500+i)
        noise=rng.normal(size=(HORIZON,2))*(.24-.18*i/(T-1))
        t.live.reset()
        ep=episode(bc,s,user,t.live,noise)
        t.store(ep,s.goal)
        if i>=10:
            for _ in range(48):
                t.step()
        rows.append(dict(episode=i+1,scene=s.seed,goal=s.goal,user=user,updates=t.updates,**describe(ep,s.goal)))
    assert t.updates==9120
    vals=t.net.state_dict()
    assert all(torch.isfinite(x).all() for x in vals.values())
    torch.save(vals,RUN/f'{name}_{seed:02}.pt')
    write(RUN/f'{name}_{seed:02}.csv',rows)
    print(name,seed,t.size,t.updates,round(time.monotonic()-start,1),flush=True)

def write(path,rows):
    with open(path,'w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)

def load(name,seed):
    net=Model(ENV_ONLY.get(name,FOLLOW.get(name,name)))
    net.load_state_dict(torch.load(RUN/f'{name}_{seed:02}.pt',map_location='cpu',weights_only=True))
    return net.eval()

if __name__=='__main__':
    assert sys.argv[1] in TRAIN_ARMS
    train(sys.argv[1],int(sys.argv[2]))
