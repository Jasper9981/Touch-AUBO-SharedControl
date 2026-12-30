"""Shared, frozen sub-policy head and paired DDPG training. No test data used."""
import copy
import csv
import sys
from pathlib import Path
import numpy as np
import torch
from torch import nn
from task import peak_score, norm, unit, USERS, scene, episode, describe, HORIZON
from policy import Policy

torch.set_num_threads(1)
RUN=Path('runs')
N_SEEDS=12
EPISODES=200
INTERVAL=40
BATCH=128
GAMMA=.88
TAU=.005
VALID=[(u,820002+60*i+j) for i,u in enumerate(USERS) for j in range(24)]

def mlp(*widths):
    layers=[]
    for i,(a,b) in enumerate(zip(widths,widths[1:])):
        if i:
            layers.append(nn.ReLU())
        layers.append(nn.Linear(a,b))
    return nn.Sequential(*layers)

def head_net():
    return mlp(15,32,32,32,2)

def actor_net():
    return mlp(4,16,16,16,2)

def bound(a):
    return a/a.norm(dim=-1,keepdim=True).clamp_min(1.)

def decode(z,y):
    return torch.stack((y[:,0],y[:,1]*z[:,3]),dim=1)

def save(path,head,actor):
    torch.save(dict(head=head.state_dict(),actor=actor.state_dict()),path)

def load(path):
    weights=torch.load(path,map_location='cpu',weights_only=True)
    head,actor=head_net(),actor_net()
    head.load_state_dict(weights['head'])
    head.requires_grad_(False)
    actor.load_state_dict(weights['actor'])
    return head,actor

def encode(s,r):
    # Represent the proposed velocity in the robot-aligned plane. The second
    # basis vector is oriented toward the user. All cues come from state.
    x=unit(r)
    y=np.stack((-x[...,1],x[...,0]),-1)
    h=s[...,15:]
    y=y*np.where((h*y).sum(-1)>=0,1.,-1.)[...,None]
    basis=np.stack([x,y],-2).astype('f')
    density=peak_score(s[...,:6].reshape(s.shape[:-1]+(3,2)),s[...,6:9])
    z=np.stack((norm(r),(density-.91)*5.,(h*x).sum(-1),(h*y).sum(-1)),axis=-1)
    return z.astype('f'),basis


def pretrain():
    torch.manual_seed(844)
    bc=Policy()
    episodes=[episode(bc,scene(60000+i),USERS[i%4])['state'] for i in range(360)]
    states=torch.from_numpy(np.concatenate(episodes))
    label=states[:,:6].reshape(-1,3,2)[torch.arange(len(states)),states[:,6:9].argmax(1)]
    count=sum(map(len,episodes[:-36]))
    head,actor=head_net(),actor_net()
    for net,inputs,n in [(head,states[:,:15],3500),(actor,None,1800)]:
        if inputs is None:
            with torch.no_grad():
                state,frame=encode(states.numpy(),head(states[:,:15]).numpy())
                inputs=torch.from_numpy(state)
                label=torch.bmm(torch.from_numpy(frame),label[:,:,None])[:,:,0]
        opt=torch.optim.Adam(net.parameters(),lr=.003)
        for i in range(n):
            idx=torch.randint(count,(256,))
            pred=net(inputs[idx])
            if net is actor: pred=decode(inputs[idx],pred)
            loss=nn.functional.mse_loss(pred,label[idx])
            opt.zero_grad(set_to_none=True)
            loss.backward()
            opt.step()
            if i==int(.8*n):
                opt.param_groups[0]['lr']=.0006
        with torch.no_grad():
            target=net(inputs[count:])
            if net is actor: target=decode(inputs[count:],target)
            err=(target-label[count:]).norm(dim=-1)
        print('head' if net is head else 'actor', 'held-out L2',float(err.mean()),'train steps',count)
    save(RUN/'pre.pt',head,actor)

def forward_numpy(net):
    params=[(layer.weight.detach().numpy().T,layer.bias.detach().numpy())
            for layer in net if isinstance(layer,nn.Linear)]
    def f(x):
        for i,(w,b) in enumerate(params):
            x=x@w+b
            if i+1!=len(params):
                np.maximum(x,0,out=x)
        return x
    return f

def controller(head,actor):
    # Parameter views track Adam's in-place updates between interaction steps.
    embed,output=forward_numpy(head),forward_numpy(actor)
    def act(s):
        z,frame=encode(s,embed(s[:15]))
        q=output(z)
        q[1]*=z[3]
        a=q@frame
        return a/max(1.,np.linalg.norm(a))
    return act

class Learner:
    def __init__(self,seed,combined):
        torch.manual_seed(53320+seed)
        self.head,self.actor=load(RUN/'pre.pt')
        self.act=controller(self.head,self.actor)
        self.combined=combined
        self.critic=mlp(6,128,128,1)
        self.actor_target=copy.deepcopy(self.actor).requires_grad_(False)
        self.critic_target=copy.deepcopy(self.critic).requires_grad_(False)
        self.opt_a=torch.optim.Adam(self.actor.parameters(),lr=.0001)
        self.opt_c=torch.optim.Adam(self.critic.parameters(),lr=.001)
        self.buffer=torch.empty((EPISODES*HORIZON,12))
        self.count=self.updates=0

    @torch.no_grad()
    def commit(self,ep):
        # The head is frozen, so the 4-D representation can be cached exactly.
        s=torch.from_numpy(ep['state'])
        state,frame=encode(s.numpy(),self.head(s[:,:15]).numpy())
        z=torch.from_numpy(state)
        r=ep['env']+ep['agree'] if self.combined else ep['env']
        batch=self.buffer[self.count:self.count+len(z)]
        batch[:,:4]=z
        batch[:,4:6]=torch.from_numpy((frame@ep['cmd'][...,None])[...,0])
        batch[:,6]=torch.from_numpy(r)/10.
        batch[:,7]=GAMMA
        batch[-1,7]=0.
        batch[:-1,8:]=z[1:]
        batch[-1,8:]=0.
        self.count+=len(z)

    def update(self):
        if self.count<512:
            return
        batch=self.buffer[torch.randint(self.count,(BATCH,))]
        z,nxt=batch[:,:4],batch[:,8:]
        with torch.no_grad():
            next_a=bound(decode(nxt,self.actor_target(nxt)))
            y=batch[:,6:7]+batch[:,7:8]*self.critic_target(torch.cat([nxt,next_a],1))
        loss=nn.functional.mse_loss(self.critic(batch[:,:6]),y)
        self.opt_c.zero_grad(set_to_none=True)
        loss.backward()
        self.opt_c.step()
        self.critic.requires_grad_(False)
        objective=-self.critic(torch.cat([z,bound(decode(z,self.actor(z)))],1)).mean()
        self.opt_a.zero_grad(set_to_none=True)
        objective.backward()
        self.opt_a.step()
        self.critic.requires_grad_(True)
        with torch.no_grad():
            for net,slow in [(self.actor,self.actor_target),(self.critic,self.critic_target)]:
                for a,b in zip(net.parameters(),slow.parameters()):
                    b.lerp_(a,TAU)
        self.updates+=1

def train(seed,method):
    combined=method=='combined'
    ddpg=Learner(seed,combined)
    bc=Policy()
    rng=np.random.default_rng(72822+seed)
    modes=rng.permutation(np.tile(USERS,EPISODES//4))
    prefix=RUN/f'{method}_{seed:02}'
    rows=[]
    for k,user in enumerate(modes,1):
        s=scene(510000+seed*500+k)
        noise=rng.normal(size=(HORIZON,2))*(.24-.18*(k-1)/(EPISODES-1))
        ep=episode(bc,s,user,ddpg.act,noise,update=ddpg.update)
        ddpg.commit(ep)
        row=dict(episode=k,user=user,scene=s.seed,updates=ddpg.updates,**describe(ep,s.goal),
                 val_env='',val_return='',val_success='')
        if k%INTERVAL==0:
            val=[episode(bc,scene(v),u,ddpg.act) for u,v in VALID]
            e=np.mean([v['env'].sum() for v in val])
            a=np.mean([v['agree'].sum() for v in val])
            row.update(val_env=e,val_return=e+a if combined else e,
                       val_success=sum(v['end']=='success' for v in val))
            save(f'{prefix}_{k:03}.pt',ddpg.head,ddpg.actor)
            print(f'{prefix} {k:3d} val success {row["val_success"]}/{len(VALID)} return {row["val_return"]:.2f}')
        rows.append(row)
    with open(f'{prefix}.csv','w',newline='') as out:
        writer=csv.DictWriter(out,fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)

if __name__=='__main__':
    if sys.argv[1:]==['pretrain']:
        pretrain()
    elif sys.argv[1]=='train':
        for method in (sys.argv[3:] or ['env','combined']):
            train(int(sys.argv[2]),method)
    else:
        raise SystemExit("Use pretrain, or train SEED")
