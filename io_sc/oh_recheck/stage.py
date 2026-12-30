"""Reproduce the two independent distance curves of Oh Fig. 3 and audit the reward reference."""
import sys
from evaluate import *
from summarize import get,write,results
from statistics import mean
SAMPLES=np.arange(101)
WIN=[(0,30),(40,60),(60,80),(90,101)]
def windows(d):return [d[l:r].mean() for l,r in WIN]
def signed(w):return int(all(v*q>0 for v,q in zip(w,[1,-1,1,-1])))
def replay(z):
    p,m,i=z
    setup(p)
    bc=Policy()
    pol=model(p,m,i)
    raw=[r for r in get(out/f'{p}_{m}_{i:02}.csv') if r['user']=='straight' and r['part']=='test']
    assert len(raw)==60
    a=[]
    for r in raw:
        s=task.scene(int(r['scene']))
        pol.reset()
        ep=task.episode(bc,s,'straight',pol)
        h,v,b=ep['h'],ep['cmd'],ep['belief']
        auto=ep['auto']
        true=ep['state'][:,:6].reshape(-1,3,2)[:,s.goal]
        assert np.array_equal(auto,ep['state'][:,:6].reshape(-1,3,2)[np.arange(len(v)),b.argmax(1)])
        assert ep['end']==r['end'] and len(v)==int(r['steps']) and (ep['gap'].min()<=0)==bool(int(r['collision']))
        target=np.where(ep['multi'][:,None],h,true)
        # A direction-only reference to match the straight user's unit speed for the agreement reward.
        ref=task.unit(target)
        grid=np.linspace(0,100,len(v))
        interp=lambda y:np.interp(SAMPLES,grid,y)
        near=np.rint(SAMPLES*(len(v)-1)/100).astype(int)
        curves=dict(human=interp(task.norm(v-h)),robot=interp(task.norm(v-auto)),
          correct=(b.argmax(1)==s.goal)[near]*100.,multi=ep['multi'][near]*100.,
          label_D=interp(task.norm(ref-auto)-task.norm(ref-h)),rho=interp(task.norm(ep['p'][:-1]-s.obstacle)*1000.),
          h_auto=interp(task.norm(h-auto)),magnitude=interp(task.norm(v)))
        curves['D']=curves['robot']-curves['human']
        np.testing.assert_allclose(windows(curves['D']),[float(r[f'D{k}']) for k in range(1,5)],atol=1e-7)
        a.append(np.stack(list(curves.values())))
    return p+'_'+m,i,list(curves),np.array(a)
def main():
    chosen={r['condition']:int(r['seed']) for r in get(results/'selection.csv') if r['chosen']=='1'}
    cases=jobs('new')+[(p,m,i) for p,m,i in jobs('frozen') if p=='v4' and m in ('oh','ohenv','cancel')]
    if '--core' not in sys.argv:cases.extend([('scaled','cancel',i) for i in range(12)])
    data={}
    with Pool(int(os.environ.get("WORKERS","2"))) as pool:
        for cond,i,keys,arr in pool.imap_unordered(replay,cases):
            data.setdefault(cond,{})[i]=arr
    curve=[];stat=[];seeds=[]
    for cond in sorted(data):
        a=np.array([data[cond][i] for i in range(12)])
        for i in range(12):
            ep=a[i].mean(0)
            w=windows(ep[keys.index('D')])
            alt=ep[keys.index('D'),80:].mean()
            seeds.append(dict(condition=cond,seed=i,D1=w[0],D2=w[1],D3=w[2],D4=w[3],sign=signed(w),D80=alt,sign80=signed(w[:3]+[alt])))
        panels={'all':a.mean((0,1))}
        if cond in chosen:
            sel=a[chosen[cond]]
            panels.update(selected15=sel[:15].mean(0),selected60=sel.mean(0))
        for panel,v in panels.items():
            values=dict(zip(keys,v))
            for j in SAMPLES:
                curve.append(dict(condition=cond,panel=panel,percent=j,**{k:x[j] for k,x in values.items()}))
            for key in ('D','multi','human','robot','correct','rho','label_D','h_auto','magnitude'):
                w=windows(values[key])
                tail=values[key][80:].mean()
                stat.append(dict(condition=cond,panel=panel,measure=key,S1=w[0],S2=w[1],S3=w[2],S4=w[3],tail80=tail,
                   pattern=signed(w) if key in ('D','label_D') else '',pattern80=signed(w[:3]+[tail]) if key in ('D','label_D') else ''))
                if key in ('D','label_D'): print(cond,panel,key,' '.join(f'{x:+.3f}' for x in w))
    write('stage_curves.csv',curve)
    write('stage_windows.csv',stat)
    write('stage_seeds.csv',seeds)
if __name__=='__main__':main()
