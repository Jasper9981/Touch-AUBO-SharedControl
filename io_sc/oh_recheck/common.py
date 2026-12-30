"""Offline study. No devices, no writes in the v4 tree."""
from pathlib import Path
import os,sys
ROOT=Path(__file__).resolve().parent
V4=ROOT.parent/'v4'
sys.path.insert(0,str(V4))
import numpy as np
from scipy.special import i0e
import agent,task
from policy import Policy
assert Path(task.__file__).resolve().parent==V4
assert Path.cwd()==ROOT
original=task.approaches
peak_v4=task.peak_score
def no_guide(bc,p,g,o):
    # Same pre-grasp point as v4; only delete the post-BC tangent and normalization block.
    via=g.copy()
    lateral=np.abs(g[:,0]-p[0])
    via[:,1]-=task.PREGRASP*lateral/(lateral+.018)
    return bc(p,via,o)
def peak_b(sub,b):
    k=b.astype(float)
    means=task.unit(sub.astype(float))
    dots=np.clip(means@means.swapaxes(-2,-1),-1.,1.)
    density=np.exp(k[...,None]*(dots-1))/(2*np.pi*i0e(k)[...,None])
    return (b[...,None]*density).sum(axis=-2).max(axis=-1)
def setup(profile):
    assert profile in ['v4','without','env','belief','scaled']
    task.approaches=original if profile=='v4' else no_guide
    task.peak_score=peak_b if profile=='belief' else peak_v4
    task.PEAK=.210 if profile=='belief' else .91
if __name__=='__main__':
    setup('belief')
    assert not Path('base/strict/runs/pre.pt').exists()
    agent.direct.RUN=Path('base/strict/runs')
    agent.direct.pretrain()
