from basecase import *
from multiprocessing import Pool
out=H/'crossed'
def run(key):
    m,j=key;file=out/f'{m}_{j:02}.csv'
    if file.exists()and len(read(file))==360:return
    agent.RUN=H/('models' if j<12 else 'confirm')
    bc=Policy()
    ctl=agent.Live(agent.load(m,j))
    if j<12:prior=read(H/'raw'/file.name)
    else:prior=[r for r in read(H/'confirm'/('test_'+file.name))if r['checkpoint']=='200']
    seen={int(z['scene']):z for z in prior}
    output=[]
    for b,(base,n) in enumerate([(83160000,60),(83220000,30)]):
        for g,u in enumerate(task.USERS):
            for i in range(n):
                k=base+300*g+i
                if k not in seen or i==0:
                    ctl.reset()
                    s=task.scene(k)
                    ep=task.episode(bc,s,u,ctl,devices=False)
                    r=task.describe(ep,s.goal)
                    if k in seen:assert all(str(r[h])==seen[k][h] for h in ['clean','end','steps','collision'])
                else:r=seen[k]
                output.append(dict(seed=j,method=m,layout_batch=b,user=u,scene=k,**{h:r[h]for h in ['clean','steps','end','collision']}))
    write(file,output)
def stats():
    rng=np.random.default_rng(781)
    x=np.array([[[int(t['clean'])for t in read(out/f'{m}_{j:02}.csv')]for j in range(24)]for m in ('cancel','cancelS')])
    results=[]
    assert x.shape==(2,24,360)
    def weights(k,n):
        return rng.multinomial(k,[1/k]*k,size=(10000,n)).reshape(10000,-1)/k
    ww=np.c_[weights(60,4)*60,weights(30,4)*30]
    ss=weights(12,2)*12
    for a,(jj,kk) in enumerate([(0,12),(12,24),(0,24)]):
        for b,(t,u) in enumerate([(0,240),(240,360),(0,360)]):
            full,stop=x[:,jj:kk,t:u]
            sd=ss[:,jj:kk]/(kk-jj)
            wd=ww[:,t:u]/(u-t)
            assert np.allclose(sd.sum(1),1) and np.allclose(wd.sum(1),1)
            d=full-stop
            v=np.einsum('ij,ij->i',sd@d,wd)*100
            results.append(dict(seed_range=f'{jj}-{kk-1}',layout=['A','B','AB'][b],N=full.size,
                         joint=int(full.sum()),stop=int(stop.sum()),joint_pct=full.mean()*100,stop_pct=stop.mean()*100,
                         diff=d.mean()*100,lo=np.quantile(v,.025),hi=np.quantile(v,.975)))
    write(H/'stats/crossed.csv',results)
if __name__=='__main__':
    with Pool(int(sys.argv[1]))as p:p.map(run,[(m,j)for j in range(24)for m in ('cancel','cancelS')],chunksize=1)
    stats()
