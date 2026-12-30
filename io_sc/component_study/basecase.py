from pathlib import Path
import os,sys,csv,json
H=Path(__file__).resolve().parent
R=H.parent
REF=R/'oh_recheck'
os.chdir(REF)
sys.path.insert(0,str(REF))
from common import task,agent,Policy,setup,no_guide
import torch,numpy as np
torch.set_num_threads(1)
setup('scaled')
assert task.approaches is no_guide and task.PEAK==.91
assert agent.GAMMA==.88 and agent.AUX==.1
agent.RUN=H/'models'
arms=['cancel','cancel1','cancelS','compact']
def read(f):
    with open(f,encoding='utf-8-sig') as z:return list(csv.DictReader(z))
def write(f,rows):
    tmp=f.with_suffix('.part')
    agent.write(tmp,rows);tmp.replace(f)
def nump(m,j):
    return H/'models'/f'{m}_{j:02}.pt'
def qfile(m,j):
    return nump(m,j).with_suffix('.critic.pt')
def load(p):
    return torch.load(p,map_location='cpu',weights_only=True)
