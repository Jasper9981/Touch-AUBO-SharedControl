from basecase import *
from multiprocessing import Pool
_original=agent.Train
class Capture(_original):
    def __init__(self,name,seed):
        super().__init__(name,seed)
        self.dest=qfile(name,seed)
    def step(self):
        super().step()
        if self.updates==9120:
            torch.save(self.value.state_dict(),self.dest)
def job(x):
    m,j=x
    agent.Train=Capture
    p=nump(m,j)
    if not (p.exists() and qfile(m,j).exists() and p.with_suffix('.csv').exists() and len(read(p.with_suffix('.csv')))==200):
        agent.train(m,j)
    rows=read(p.with_suffix('.csv'))
    assert all(int(r['updates'])==48*max(i-9,0) for i,r in enumerate(rows))
    assert all(torch.isfinite(v).all() for v in load(qfile(m,j)).values())
    return dict(method=m,seed=j,updates=rows[-1]['updates'],steps=sum(int(r['steps']) for r in rows))


def check_pairs(j):
    # Use the models generated in this checkout, never private reference snapshots.
    logs=[read(nump(m,j).with_suffix('.csv')) for m in arms]
    for rows in logs:
        assert len(rows)==200
        assert rows[:11]==logs[0][:11]
        assert all(all(a[k]==b[k] for k in ('user','goal','scene','updates'))
                   for a,b in zip(rows,logs[0]))


if __name__=='__main__':
    with Pool(int(sys.argv[1])) as pool:
        results=pool.map(job,[(m,j) for j in range(12) for m in arms],chunksize=1)
    for j in range(12):check_pairs(j)
    write(H/'stats/training_audit.csv',results)
