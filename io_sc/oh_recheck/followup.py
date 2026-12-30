"""Train three matched controls on the unassisted candidate generator."""
from evaluate import *
from pathlib import Path
import time
def extra():
    return [('scaled',m,i) for i in range(12) for m in ('local','td3','cancel')]
def head_check():
    read=lambda f:torch.load(f,map_location='cpu',weights_only=True)['head']
    a,b=map(read,['base/runs/pre.pt','base/strict/runs/pre.pt'])
    assert set(a)==set(b) and all(torch.equal(x,b[k]) for k,x in a.items())
def train_and_test(z):
    p,m,i=z
    setup(p)
    agent.RUN=ROOT/'runs'/p
    f=agent.RUN/f'{m}_{i:02}.csv'
    if not (f.exists() and f.with_suffix('.pt').exists() and len(f.read_text().splitlines())==201):
        print('start',m,i,flush=True)
        agent.train(m,i)
    job(z)
if __name__=='__main__':
    setup('scaled')
    agent.old.RUN=ROOT/'base/runs'
    agent.old.RUN.mkdir(parents=True,exist_ok=True)
    if not (agent.old.RUN/'pre.pt').is_file():agent.old.pretrain()
    head_check()
    print('Frozen heads match')
    with Pool(int(sys.argv[1])) as pool:
        list(pool.imap_unordered(train_and_test,extra()))
