from basecase import *
import itertools
OUT=H/'stats'
n=10000
rng=np.random.default_rng(122930)
def samples(k,g=1):
    return rng.multinomial(k,[1/k]*k,size=(n,g)).reshape(n,-1)/(g*k)
sd=samples(12)
ld=samples(60,4)
sw=samples(10,6)
one=samples(60)
flips=np.asarray(list(itertools.product([-1,1],repeat=12)))
def pval(d):
    return np.mean(abs(flips@d)>=abs(d.sum())-1e-11)
def intval(v):
    return np.quantile(v,[.025,.975])
def entry(what,k,vs,bs):
    assert vs.shape==(12,) and bs.shape==(n,) and np.isfinite(bs).all()
    l,h=intval(bs)
    return dict(task=what,metric=k,diff=vs.mean(),lo=l,hi=h,npos=int((vs>1.e-12).sum()),nneg=int((vs< -1.e-12).sum()),p_swap=pval(vs),p_holm='')
def blocks(pref=''):
    data={}
    for m in arms:
        rows=[read(H/'raw'/f'{pref}{m}_{i:02}.csv')for i in range(12)]
        for i,group in enumerate(rows):
            assert all(t['method']==m and int(t['seed'])==i for t in group)
            if pref=='switch_':group.sort(key=lambda r:(r['old'],r['goal'],r['scene']))
            keys=[(r['scene'],r['goal'],r['user'])for r in group]
            if i==0 and m==arms[0]:pair=keys
            assert keys==pair and len(set(keys))==(60 if pref=='switch_' else 240)
        data[m]={k:np.array([[float(r[k])for r in rs] for rs in rows])for k in rows[0][0] if k not in ['method','seed','user','scene','goal','end','old']}
    return data
def pack(dat,w):
    b={};v={}
    for k,a in dat.items():
        v[k]=a.mean(1)
        b[k]=np.einsum('ij,ij->i',sd@a,w)
    return v,b
contrasts={'K':[.5,-.5,.5,-.5],'J':[.5,.5,-.5,-.5],'K_at_joint':[1,-1,0,0],'J_at_dual':[1,0,-1,0],
           'K_at_stop':[0,0,1,-1],'J_at_single':[0,1,0,-1],'interaction':[1,-1,-1,1],'both_on_vs_off':[1,0,0,-1]}
stats=[];means=[];seeds=[];pri=[]
def factorial(label,ds,w):
    z=[pack(ds[m],w) for m in arms]
    for i,m in enumerate(arms):
        v,b=z[i]
        means.append(dict(task=label,method=m,**{k:t.mean() for k,t in v.items()}))
        for j in range(12):seeds.append(dict(task=label,method=m,seed=j,**{k:t[j] for k,t in v.items()}))
    for a,c in contrasts.items():
        for k in z[0][0]:
            vs,bs=[sum(z[i][l][k]*coef for i,coef in enumerate(c)) for l in range(2)]
            r=entry(label,k,vs,bs);r['effect']=a
            stats.append(r)
            if label=='test' and ((k=='clean' and a in ('J','K')) or (k=='e2' and a=='J')):pri.append(r)
def joined(file,items):
    cols=list(dict.fromkeys(k for r in items for k in r))
    write(OUT/file,[{k:r.get(k,'') for k in cols} for r in items])
main=blocks()
factorial('test',main,ld)
for i,u in enumerate(task.USERS):
    factorial(u,{m:{k:x[:,i*60:i*60+60] for k,x in d.items()}for m,d in main.items()},one)
factorial('change',blocks('switch_'),sw)
# common successes only, report counts, descriptive only
common=np.logical_and.reduce([a['clean'] for a in main.values()])
cm=[]
for m,ds in main.items():
    cm.append(dict(method=m,count=common.sum(),**{k:ds[k][common].mean() for k in ['time_s','distance_cm','min_gap_mm','deviation','cosine','delta','reverse']}))
write(OUT/'common_success.csv',cm)
# Specialised values. Fit is fixed on calibration layouts. Re-estimate test denominators for each bootstrap.
vals={}
for m,d in blocks('readout_').items():
    def metrics(z):
        scaled={k:z[k]/z['base_'+k[-1]] for k in z if k[-2:] in ('_E','_A') and not k.startswith('base')}
        for which in ['sum','quad','pair','raw']:
            if which+'_E' in scaled:scaled[which+'_both']=(scaled[which+'_E']+scaled[which+'_A'])/2
        scaled['raw_total']=z['raw_total']
        return scaled
    # For ratios, normalise each model on the sampled test layouts before
    # averaging those ratios over resampled seeds. This matches the estimand.
    vs=metrics({k:x.mean(1) for k,x in d.items()})
    ratios=metrics({k:ld@x.T for k,x in d.items()})
    bs={k:np.sum(sd*y,axis=1) for k,y in ratios.items()}
    vals[m]=[vs,bs]
    means.append(dict(task='values',method=m,**{k:t.mean() for k,t in vals[m][0].items()}))
    seeds.extend([dict(task='values',method=m,seed=i,**{k:t[i] for k,t in vals[m][0].items()}) for i in range(12)])
for la,models in [('joint',['cancel']),('stop',['cancelS']),('pooled',['cancel','cancelS'])]:
    for mode in ('sum','quad','single'):
        for var in ('E','A','both'):
            def contrast(m,j):
                b={'cancel':'cancel1','cancelS':'compact'}[m] if mode=='single' else m
                ref=('sum' if mode=='single' else mode)+'_'+var
                return vals[m][j]['pair_'+var]-vals[b][j][ref]
            r=entry('values',var,*[np.mean([contrast(m,j)for m in models],0)for j in range(2)])
            r.update(effect=la+'_pair_minus_'+mode)
            if la=='pooled' and mode=='sum' and var=='both':pri.append(r)
            stats.append(r)
    vs,bs=[np.mean([vals[m][j]['raw_total']-vals[{'cancel':'cancel1','cancelS':'compact'}[m]][j]['raw_total'] for m in models],0) for j in range(2)]
    rr=entry('values','raw_total',vs,bs);rr['effect']=la+'_dual_minus_single';stats.append(rr)
assert len(pri)==4
h=0
for i,row in enumerate(sorted(pri,key=lambda r:r['p_swap'])):
    h=max(h,min(1,(4-i)*row['p_swap']));row['p_holm']=h
for f,rows in [('effects.csv',stats),('primary.csv',pri),('means.csv',means),('seeds.csv',seeds)]:joined(f,rows)
for r in pri:print(r)
