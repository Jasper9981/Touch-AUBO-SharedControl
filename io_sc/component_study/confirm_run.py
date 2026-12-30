from basecase import *
from multiprocessing import Pool
import time
folder=H/'confirm'
agent.RUN=folder
Train0=agent.Train
class Trace(Train0):
    def __init__(self,name,seed):
        super().__init__(name,seed)
        self.id=f'{name}_{seed:02}'
    def step(self):
        super().step()
        if self.updates in (1920,4320,6720,9120):
            torch.save(self.net.state_dict(),folder/f'{self.id}_after{self.updates//48+10}.pt')
            if self.updates==9120:torch.save(self.value.state_dict(),folder/f'{self.id}_critic.pt')
def run(x):
    m,j=x
    agent.Train=Trace
    name=f'{m}_{j:02}'
    log=folder/f'{name}.csv'
    if not log.exists() or len(read(log))!=200:
        agent.train(m,j)
    path=folder/f'test_{name}.csv'
    if path.exists() and len(read(path))==480:return
    policy=Policy()
    rows=[]
    net=agent.load(m,j)
    for n in (50,100,150,200):
        net.load_state_dict(load(folder/f'{name}_after{n}.pt'))
        control=agent.Live(net)
        for ui,u in enumerate(task.USERS):
            for k in range(83220000+ui*300,83220030+ui*300):
                control.reset()
                s=task.scene(k)
                ep=task.episode(policy,s,u,control,devices=False)
                rows.append(dict(method=m,seed=j,checkpoint=n,user=u,scene=k,goal=s.goal,**task.describe(ep,s.goal)))
    assert all(torch.equal(a,b) for a,b in zip(net.state_dict().values(),load(folder/f'{name}.pt').values()))
    write(path,rows)
    print('ok',m,j,flush=True)
if __name__=='__main__':
    if '--wait' in sys.argv:
        while len(list((H/'models').glob('*.csv')))<38:time.sleep(3)
    with Pool(int(sys.argv[1]))as pool:pool.map(run,[(m,j)for j in range(12,24)for m in ('cancel','cancelS')],chunksize=1)
