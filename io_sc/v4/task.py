"""Planar task adapter for Oh et al. (IROS 2021), sections III and IV.
Only the user generator, termination and hindsight labels see the true target.
An action in the network and rewards is dimensionless, in units of 120 mm/s.
"""
from dataclasses import dataclass
import numpy as np
from scipy.special import i0e
from policy import DT,STEP,VMAX

USERS = ('noisy05','noisy10','straight','biased')
METHODS = ('direct','env','combined')
RADIUS = .050
REACH = .010
HORIZON = 88
BETA = 3.
PEAK = .91
PREGRASP = .076
def norm(x):
    return np.sqrt((x*x).sum(-1))


def cap(x):
    return x/np.maximum(1.,norm(x))[...,None]


def unit(x):
    return x/np.maximum(1e-9,norm(x))[...,None]


@dataclass
class Scene:
    seed: int
    start: np.ndarray
    goals: np.ndarray
    goal: int
    obstacle: np.ndarray
    offset: np.ndarray
    noise: np.ndarray


def scene(seed):
    rng=np.random.default_rng(seed)
    start=rng.uniform([.16,.016],[.34,.048])
    goals=np.array([[.085,.46],[.25,.46],[.415,.46]])+rng.uniform([-.035,-.028],[.035,.028],(3,2))
    obstacle=rng.uniform([.5*start[0]+.085,.193],[.5*start[0]+.165,.264])
    angle=rng.uniform(0,2*np.pi)
    offset=rng.uniform(.004,.032)*np.array([np.cos(angle),np.sin(angle)])
    return Scene(int(seed),start,goals,int(seed%3),obstacle,offset,rng.standard_normal((HORIZON,2)))


def segment_gap(p,q,o):
    v=q-p
    t=max(0., min(1.,float((o-p)@v)/max(float(v@v),1e-15)))
    return float(norm(p+t*v-o))-RADIUS


def simulate_user(task,user,p,t,candidates,biased=None):
    if user=='straight':
        return unit(task.goals[task.goal]-p)
    if user=='biased':
        return biased
    if user not in USERS:
        raise ValueError(user)
    sigma=.5 if user=='noisy05' else 1.
    return cap(candidates[task.goal]+sigma*task.noise[t])


def posterior(start,proposed,goals,t):
    r=max(1.,float(norm(goals-proposed).min())/STEP)
    initial=((goals-start)**2).sum(-1)/((t+r)*DT**2)
    remaining=((goals-proposed)**2).sum(-1)/(r*DT**2)
    # Uniform prior, matching the equal frequencies of the three goals.
    logits=BETA*(initial-remaining)
    b=np.exp(logits-logits.max())
    return b/b.sum()


def observe(p,goals,obstacle,h,sub,start,t):
    proposed=p+h*STEP*3.0
    b=posterior(start,proposed,goals,t+3)
    d=norm(goals-p)
    state=np.concatenate([sub.ravel(),b,(p-.25)*4,d*2,[norm(p-obstacle)*2],h])
    return state.astype('f'),b


def approaches(bc,p,g,o):
    # Tangential approach to each cylinder, along the table y-axis.
    # Lateral error in the gripper frame determines the remaining via-point offset.
    via=g.copy()
    lateral=np.abs(g[:,0]-p[0])
    via[:,1]-=PREGRASP*lateral/(lateral+.018)
    # Approximate finite gripper clearance during very close passes.
    a=bc(p,via,o)
    u=p-o
    rho=norm(u)
    if rho<.139:
        radial=u/max(rho,1e-6)
        tangent=np.array([-radial[1],radial[0]])*np.sign(radial[0])
        guide=unit(tangent+np.clip((.085-rho)*34.+1.5*max(0.,radial[1]),-.12,1.5)*radial)
        strength=1.*np.clip((.139-rho)/.047,0.,1.)*np.clip((abs(radial[0])-.18)*2.7,0.,1.)
        # Head-on approaches used to lose the common tangent even if less
        # than a single step of free space remained. Preserve both bypass options
        # outside the clearance zone. For close calls use the nearest side.
        if rho<.095 and radial[1]<0.:
            strength=max(strength,min(1.,(.095-rho)/.018))
        a=unit((1.-strength)*a+strength*guide)
    return a


def peak_score(sub,b):
    # Oh dissertation pp. 125-126, 129. Sample only at component means.
    # Rows are components, columns are candidate evaluation directions.
    k=5.+4.5*b.astype(float)
    means=unit(sub.astype(float))
    dots=np.clip(means@means.swapaxes(-2,-1),-1.,1.)
    density=np.exp(k[...,None]*(dots-1))/(2*np.pi*i0e(k)[...,None])
    return (b[...,None]*density).sum(axis=-2).max(axis=-1)


def retrospective(states,actions,goal):
    """Episode-level feedback (Alg. 2). goal is disclosed only at termination."""
    sub=states[:,:6].reshape(-1,3,2)
    b=states[:,6:9]
    h=states[:,-2:]
    multi=peak_score(sub,b)<PEAK
    target=np.where(multi[:,None],h,sub[:,goal])
    agree=-((unit(target)-unit(actions))**2).sum(-1)-abs(norm(h)-norm(actions))
    return agree,multi


def episode(bc,scene_spec,user,actor=None,explore=None,devices=False,update=None):
    """Fast Cartesian training environment or closed-loop kinematic simulation."""
    s=scene_spec
    p=s.start.copy()
    poses=[p.copy()]
    q,qt,reanchor=[],[],[]
    pair=None
    if devices:
        from devices import DevicePair
        pair=DevicePair()
        q0,p=pair.step_aubo(p)
        q.append(q0)
        poses[0]=p.copy()
    rows=[]
    g=np.vstack([s.goals,s.goals[s.goal]+s.offset]) if user=='biased' else s.goals
    end='timeout'
    for t in range(HORIZON):
        cand=approaches(bc,p,g,s.obstacle)
        sub=cand[:3]
        h=simulate_user(s,user,p,t,sub,cand[-1])
        if pair is not None:
            tq,dh,re=pair.step_touch(h*STEP)
            qt.append(tq)
            reanchor.append(bool(re))
            h=dh/STEP
        state,b=observe(p,s.goals,s.obstacle,h,sub,s.start,t)
        cmd=h.copy() if actor is None else actor(state)
        if explore is not None:
            cmd=cmd+explore[t]
        cmd=cap(cmd) if norm(h)>1.e-8 else np.zeros(2)
        if update is not None:
            update()
        target=p+STEP*cmd
        new=np.clip(target,0,.5)
        outside=np.any(abs(new-target)>1e-8)
        if pair is not None:
            qi,new=pair.step_aubo(new)
            q.append(qi)
        gap=segment_gap(p,new,s.obstacle)
        dist=norm(s.goals-new)
        if np.min(dist)<=REACH:
            end='success' if np.argmin(dist)==s.goal else 'wrong_target'
        reward=10.*(end=='success')-2.*outside-10.*(gap<=0.)
        rows.append((state,cmd,reward,gap,outside))
        p=new
        poses.append(p.copy())
        if end!='timeout':
            break
    st,ac,r,gap,outside=(np.asarray(x) for x in zip(*rows))
    ac=ac.astype('f')
    agree,multi=retrospective(st,ac,s.goal)
    b=st[:,6:9]
    sub=st[:,:6].reshape(-1,3,2)
    return dict(state=st,cmd=ac,env=r.astype('f'),agree=agree,multi=multi,p=np.array(poses),
                h=st[:,-2:],auto=sub[np.arange(len(b)),b.argmax(1)],belief=b,
                outside=outside,gap=gap,end=end,q=np.asarray(q),touch_q=np.asarray(qt),reanchor=np.asarray(reanchor))


def describe(ep,goal):
    gap=ep['gap']
    n=len(gap)
    return dict(steps=n,boundary_steps=int(ep['outside'].sum()),success=int(ep['end']=='success'),collision=int(gap.min()<=0),
                clean=int(ep['end']=='success' and gap.min()>0),end=ep['end'],
                distance_cm=100*norm(np.diff(ep['p'],axis=0)).sum(),min_gap_mm=gap.min()*1000.,
                correct=np.mean(ep['belief'].argmax(1)==goal),env_return=ep['env'].sum(),
                agree_return=ep['agree'].sum(),multi_fraction=ep['multi'].mean())
