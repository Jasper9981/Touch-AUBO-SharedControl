from common import *
from multiprocessing import Pool
def job(pair):
    profile,i=pair
    setup(profile)
    agent.RUN=ROOT/'runs'/profile
    agent.RUN.mkdir(exist_ok=True)
    name='ohenv' if profile=='env' else 'oh'
    csv=agent.RUN/f'{name}_{i:02}.csv'
    if csv.exists() and csv.with_suffix('.pt').exists() and len(csv.read_text().splitlines())==201:
        return
    print('start',profile,i,flush=True)
    agent.train(name,i)
    print('finished',profile,i,flush=True)
if __name__=='__main__':
    assert (ROOT/'base/strict/runs/pre.pt').exists()
    with Pool(int(os.environ.get('WORKERS', '2'))) as pool:
        list(pool.imap_unordered(job,[(m,i) for i in range(12) for m in ['env','belief','scaled']]))
