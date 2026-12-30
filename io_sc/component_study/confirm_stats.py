from basecase import *
import itertools
folder=H/'confirm'
rng=np.random.default_rng(8322)
sw=rng.multinomial(12,[1/12]*12,size=10000)/12
lw=rng.multinomial(30,[1/30]*30,size=(10000,4)).reshape(10000,-1)/120
flips=np.array(list(itertools.product([-1,1],repeat=12)))
stats=[]; byseed=[]
def outcome(exp,cond,metric,v):
    assert v.shape[:2]==(2,12)
    a,b=v
    diff=a-b
    if diff.ndim==1:boot=sw@diff;d=diff
    else:boot=np.einsum('ij,ij->i',sw@diff,lw);d=diff.mean(1)
    ci=np.quantile(boot,[.025,.975])
    t=dict(batch=exp,window=cond,metric=metric,joint=a.mean(),stop=b.mean(),diff=d.mean(),lower=ci[0],upper=ci[1],
          pos=int((d>1e-10).sum()),neg=int((d<-1e-10).sum()),p_swap=np.mean(abs(flips@d)>=abs(d.sum())-1e-10))
    stats.append(t)
    for j in range(12):
        byseed.append(dict(batch=exp,window=cond,metric=metric,seed=j+12*exp,joint=np.mean(a[j]),stop=np.mean(b[j]),diff=d[j]))
for exp in (0,1):
    dst=folder if exp else H/'models'
    def collect(prefix):
        arr=[[read(dst/f'{prefix}{m}_{i:02}.csv') for i in range(12*exp,12+12*exp)]for m in ('cancel','cancelS')]
        for aa,bb in zip(*arr):
            assert len(aa)==len(bb)==(480 if prefix else 200)
            assert all(all(a[k]==b[k] for k in ['scene','goal','user','checkpoint' if prefix else 'updates'])for a,b in zip(aa,bb))
            if not prefix:
                assert aa[:11]==bb[:11]
                assert aa[-1]['updates']==bb[-1]['updates']=='9120'
            else:
                assert [r['scene'] for r in aa[:120]]*4==[r['scene']for r in aa]
        return {k:np.array([[[float(r[k])for r in rs]for rs in runs]for runs in arr]) for k in ['clean','collision','success','env_return','steps']}
    train=collect('')
    for k,v in train.items():
        outcome(exp,'train11_200',k,v[:,:,10:].mean(-1))
    if exp:
        for k,v in collect('test_').items():
            arr=v.reshape(2,12,4,120)
            for i,t in enumerate(['50','100','150','200']):outcome(exp,t,k,arr[:,:,i])
            outcome(exp,'checkpoints_avg',k,arr.mean(2))
write(H/'stats/replication.csv',stats)
write(H/'stats/replication_seeds.csv',byseed)
for r in stats:
    if r['metric']=='clean':print(r)
