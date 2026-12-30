"""Independent paired closed loops, a common DC prefix, and calibrated readouts."""
from basecase import *
from multiprocessing import Pool
import itertools
TS=83160000
SW=83163000
CAL=83166000
gen=task.simulate_user
def simulate(s,user,p,t,sub,biased=None):
    if user!='change':return gen(s,user,p,t,sub,biased)
    g=(s.goal+1+(s.seed//3)%2)%3 if t<20 else s.goal
    return task.unit(s.goals[g]-p)
task.simulate_user=simulate
def scenes(base,n):
    return [(u,base+i*300+j) for i,u in enumerate(task.USERS) for j in range(n)]
def prefix(bc):
    # Actor-free planar direct control, same float32 conversion as oh_recheck.Manual.
    xx=[];gs=[]
    for u,k in scenes(TS,60):
        s=task.scene(k)
        ep=task.episode(bc,s,u,lambda st:st[-2:],devices=False)
        state=ep['state'][:10]
        assert len(state)==10
        trace=None
        for step in state:
            a,trace=agent.evidence(step,trace)
            xx.append(a);gs.append(s.goal)
    return np.array(xx),np.array(gs)
def fixed():
    x,g=prefix(Policy())
    np.savez_compressed(H/'raw/fixed.npz',x=x,g=g)
def fixedstats(model):
    with np.load(H/'raw/fixed.npz')as dat:
        x,g=dat['x'],dat['g']
    q=model(torch.from_numpy(x))[-1].softmax(1).numpy().astype(float)
    sub=x[:,24:30].reshape(len(x),3,2)
    move=(q[:,:,None]*sub).sum(1)
    target=sub[np.arange(len(x)),g]
    def avg(v):return v.reshape(-1,10).mean(1)
    return dict(e2=avg(((move-target)**2).sum(1)),nll=avg(-np.log(q[np.arange(len(x)),g].clip(1e-20))),brier=avg(((q-np.eye(3)[g])**2).sum(1)),acc=avg(q.argmax(1)==g))
def episode(bc,live,m,j,u,k):
    s=task.scene(k)
    live.reset()
    ep=task.episode(bc,s,u,live,devices=False)
    base=task.describe(ep,s.goal)
    # The standard retrospective consistency reward uses a fixed goal. Do not
    # export it or the fixed-goal geometric accuracy for changing-goal trials.
    for name in ('correct','agree_return','multi_fraction'):base.pop(name)
    v,h=ep['cmd'],ep['h'];pos=ep['p']
    assert np.isfinite(v).all()
    dp=task.unit(np.diff(pos,axis=0)[-10:])
    assert len(dp)==10
    valid=(task.norm(h)>1e-8)&(task.norm(v)>1e-8)
    assert valid.any()
    row=dict(method=m,seed=j,user=u,scene=k,goal=s.goal,**base,
             reverse=((dp[1:]*dp[:-1]).sum(-1)<-.9).mean(),
             time_s=len(v)*.1,wrong=int(base['end']=='wrong_target'),timeout=int(base['end']=='timeout'),
             deviation=task.norm(h-v).mean(),cosine=(1-(task.unit(h)*task.unit(v)).sum(-1))[valid].mean(),
             delta=task.norm(np.diff(v,axis=0)).mean())
    assert row['clean']==row['success']*(1-row['collision'])
    if u=='change':
        hits=np.array(live.pred)[20:40].argmax(1)==s.goal
        assert len(hits)>=5
        first=next((i for i in range(3,len(hits)+1) if hits[i-3:i].all()),21)
        row.update(old=(s.goal+1+(s.seed//3)%2)%3,confirmed5=int(first<=5),confirmed15=int(first<=15),confirmed20=int(first<=20))
        return row
    r=np.column_stack([ep['env'],ep['agree']]).astype(float)/10.
    ret=np.zeros_like(r)
    ret[-1]=r[-1]
    for t in range(len(r)-2,-1,-1):ret[t]=r[t]+agent.GAMMA*ret[t+1]
    assert np.isclose(ret[0,0],np.dot(r[:,0],agent.GAMMA**np.arange(len(r))))
    row['agree_return']=float(ep['agree'].sum())
    return row,ret,np.asarray(live.obs),v
def pack(bc,live,val,m,j,keys):
    rows,returns,x,cmd=zip(*(episode(bc,live,m,j,u,k) for u,k in keys))
    ix=np.cumsum([0]+[len(r) for r in returns])
    z,_,bs,_=live.net(torch.from_numpy(np.vstack(x)))
    act=agent.rotate(bs,torch.from_numpy(np.vstack(cmd)))
    qs=val(z,act).numpy().astype(float)
    ys=np.vstack(returns)
    return rows,ix,ys,qs
def reduce(ix,vals):
    return np.add.reduceat(vals,ix[:-1],axis=0)/np.diff(ix)[:,None]
def readout(cal,test):
    _,ix,y,q=cal
    _,ti,ty,tq=test
    def feat(q,kind):
        sq=q.sum(1)
        if kind=='sum':return np.column_stack([sq,np.ones(len(q))])
        if kind=='quad':return np.column_stack([sq,sq**2,np.ones(len(q))])
        return np.column_stack([q,np.ones(len(q))])
    w=(1/np.sqrt(np.repeat(np.diff(ix),np.diff(ix))))[:,None]
    const=reduce(ix,y).mean(0)
    den=reduce(ti,(ty-const)**2)
    out=dict(base_E=den[:,0],base_A=den[:,1],raw_total=reduce(ti,((tq.sum(1)-ty.sum(1))**2)[:,None])[:,0])
    weights={'constant':const.tolist()}
    if q.shape[1]==2:
        plain=reduce(ti,(tq-ty)**2)
        out.update(raw_E=plain[:,0],raw_A=plain[:,1])
    for kind in ['sum','quad']+(['pair'] if q.shape[1]==2 else []):
        coef=np.linalg.lstsq(w*feat(q,kind),y*w,rcond=None)[0]
        err=reduce(ti,(feat(tq,kind)@coef-ty)**2)
        out[kind+'_E']=err[:,0];out[kind+'_A']=err[:,1]
        weights[kind]=coef.tolist()
    return out,weights
@torch.no_grad()
def job(x):
    m,j=x
    dest=H/'raw'/f'{m}_{j:02}'
    if dest.with_suffix('.json').exists():return
    if not nump(m,j).exists():
        raise FileNotFoundError(nump(m,j))
    assert len(read(nump(m,j).with_suffix('.csv')))==200
    net=agent.load(m,j)
    val=agent.Value(net.name)
    val.load_state_dict(load(qfile(m,j)))
    val.eval()
    live=agent.Live(net)
    bc=Policy()
    fx=fixedstats(net)
    cal=pack(bc,live,val,m,j,scenes(CAL,30))
    test=pack(bc,live,val,m,j,scenes(TS,60))
    for a,r in [(cal,'cal'),(test,'test')]:
        np.savez_compressed(str(dest)+'_'+r+'.npz',index=a[1],returns=a[2],q=a[3])
    errors,w=readout(cal,test)
    results=[dict(r,**{k:v[i] for k,v in fx.items()}) for i,r in enumerate(test[0])]
    rr=[dict(method=m,seed=j,scene=r['scene'],user=r['user'],goal=r['goal'],**{k:v[i] for k,v in errors.items()}) for i,r in enumerate(test[0])]
    write(dest.with_suffix('.csv'),results)
    write(H/'raw'/('readout_'+dest.name+'.csv'),rr)
    rs=[episode(bc,live,m,j,'change',k) for k in range(SW,SW+60)]
    assert sorted([sum(r['old']==a and r['goal']==b for r in rs)for a in range(3)for b in range(3)if a!=b])==[10]*6
    write(H/'raw'/('switch_'+dest.name+'.csv'),rs)
    dest.with_suffix('.json').write_text(json.dumps(w))
    print('verified',m,j,flush=True)
if __name__=='__main__':
    fixed()
    with Pool(int(sys.argv[1])) as pool:pool.map(job,[(m,j) for j in range(12) for m in arms],chunksize=1)
