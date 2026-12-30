"""Fresh layouts with balanced goals permuted independently of the scene IDs."""
from evaluate import *
from summarize import get,stats,write,results
from followup import extra
from collections import Counter
dest=results/'confirmation'
dest.mkdir(exist_ok=True)
cases=jobs('new')+extra()+[('without','dc',-1)]
def schedule():
    rng=np.random.default_rng(6389051)
    return {29613000+300*j+k:(u,int(g)) for j,u in enumerate(task.USERS)
               for k,g in enumerate(rng.permutation(np.repeat(np.arange(3),20)))}
plan=schedule()
base_scene=task.scene
def new_scene(k):
    s=base_scene(k)
    s.goal=plan[k][1]
    return s
def calculate(z):
    p,m,i=z
    setup(p)
    # task.episode receives an ordinary Scene. Only the simulated user, evaluation and
    # post-episode labels have access to the assigned goal.
    task.scene=new_scene
    pol=model(p,m,i)
    bc=Policy()
    f=dest/f'{p}_{m}_{i:02}.csv'
    if f.exists():return
    data=[dict(condition=p+'_'+m,seed=i,**one(bc,pol,u,k)) for k,(u,g) in plan.items()]
    tmp=f.with_suffix('.tmp')
    agent.write(tmp,data)
    tmp.replace(f)
    print('ok',p,m,i,flush=True)
def summarize_confirmation():
    data={}
    for p,m,i in cases:
        rows=get(dest/f'{p}_{m}_{i:02}.csv')
        assert [int(r['scene']) for r in rows]==list(plan)
        assert [(r['user'],int(r['goal'])) for r in rows]==list(plan.values())
        assert Counter((r['user'],int(r['goal'])) for r in rows)==Counter({(u,g):20 for u in task.USERS for g in range(3)})
        assert all(r['condition']==p+'_'+m and int(r['seed'])==i for r in rows)
        data.setdefault(p+'_'+m,{})[i]=rows
    table=[]
    for name,byseed in data.items():
        for u in ['all',*task.USERS]:
            sub=[[r for r in a if u=='all' or r['user']==u] for a in byseed.values()]
            n=sum(stats(d)['signed_means'] for d in sub) if u=='straight' and len(sub)==12 else ''
            row=dict(condition=name,user=u,seeds_signed=n,**stats(sum(sub,[])))
            table.append(row)
            if u in ['straight','all']:print(name,u,row['success'],row['collision'],row['clean'],n)
    write('confirmation.csv',table)
    diffs=[]
    for a,b in [('scaled_cancel','scaled_'+m) for m in ('oh','local','td3')]+[('belief_oh','env_ohenv'),('scaled_oh','env_ohenv')]:
        for metric in ['success','collision','clean']:
            x=np.array([[int(r[metric])-int(s[metric]) for r,s in zip(data[a][i],data[b][i])] for i in range(12)])
            y=x.sum(1)
            diffs.append(dict(first=a,second=b,metric=metric,delta_pp=x.mean()*100,seed_wins=int(sum(y>0)),seed_losses=int(sum(y<0)),seed_ties=int(sum(y==0))))
    write('confirmation_pairs.csv',diffs)
if __name__=='__main__':
    if '--read' not in sys.argv:
        with Pool(int(os.environ.get("WORKERS", "2"))) as pool:list(pool.imap_unordered(calculate,cases))
    summarize_confirmation()
