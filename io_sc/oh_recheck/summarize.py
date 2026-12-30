"""Read complete test panels only. The seed ranking reads validation returns only."""
import csv
from collections import defaultdict
from pathlib import Path
from statistics import mean,stdev
from itertools import product
import numpy as np
from evaluate import out, ROOT, jobs, START, task
import sys
from followup import extra
results=ROOT/'results'
def get(file):
    with file.open(encoding='utf-8-sig') as f:return list(csv.DictReader(f))
def write(path,rows):
    with (results/path).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
def load(core=False):
    val=defaultdict(list);test=defaultdict(list)
    for p,m,i in jobs('new')+jobs('frozen')+([] if core else extra()):
        f=out/f'{p}_{m}_{i:02}.csv'
        rows=get(f)
        parts={'test':60}
        if m in ('oh','ohenv') and p not in ('amplitude','without'):parts['validation']=15
        expected={(part,u,START[part]+300*j+k) for j,u in enumerate(task.USERS) for part,n in parts.items() for k in range(n)}
        assert len(rows)==len(expected)
        for r in rows:
            assert (r['profile'],r['method'],int(r['seed']))==(p,m,i)
            expected.remove((r['part'],r['user'],int(r['scene'])))
            assert int(r['goal'])==int(r['scene'])%3
            assert int(r['scene'])==START[r['part']]+300*task.USERS.index(r['user'])+int(r['index'])
            assert float(r['env_return'])==10*int(r['success'])-10*int(r['contact_steps'])-2*int(r['boundary_steps'])
            assert int(r['all_four'])==int(all(float(r[f'D{j}'])*q>0 for j,q in enumerate([1,-1,1,-1],1)))
            assert int(r['clean'])==int(r['success'])*(1-int(r['collision']))
            assert int(r['collision'])==int(float(r['min_gap_mm'])<=0)
            assert (int(r['contact_steps'])>0)==bool(int(r['collision']))
            assert sum(int(r[z]) for z in ['success','wrong','timeout'])==1
            assert all(np.isfinite(float(r[z])) for z in ['distance_cm','min_gap_mm','deviation','reverse','D1','D2','D3','D4'])
            (val if r['part']=='validation' else test)[p,m,i].append(r)
    return test,val
def stats(a):
    vec=lambda key:[float(r[key]) for r in a]
    num=lambda k:int(sum(vec(k)))
    t=dict(n=len(a),success=num('success'),collision=num('collision'),clean=num('clean'),success_pct=mean(vec('success'))*100,collision_pct=mean(vec('collision'))*100,clean_pct=mean(vec('clean'))*100,wrong=num('wrong'),timeout=num('timeout'),contact_steps=num('contact_steps'),cm=mean(vec('distance_cm')),sd_cm=stdev(vec('distance_cm')),gap_mm=mean(vec('min_gap_mm')),mean_duration_s=mean(vec('steps'))*.1,deviation=mean(vec('deviation')),reverse_pct=mean(vec('reverse'))*100,multi_fraction=mean(vec('multi_fraction')))
    straight=[r for r in a if r['user']=='straight']
    windows=[mean(float(r[f'D{i}']) for r in straight) for i in range(1,5)] if straight else []
    sign=lambda seq:len(seq)==4 and all(a*b>0 for a,b in zip(seq,[1,-1,1,-1]))
    t.update({f'D{i}':v for i,v in enumerate(windows,1)})
    cs=[min(2.,max(0.,float(r['cosine']))) for r in a if r['cosine']!='']
    t.update(cosine_distance=mean(cs) if cs else '',cosine_episodes=len(cs),
             correct=mean(vec('correct')),boundary_steps=num('boundary_steps'),contact_and_success=num('success')-num('clean'))
    t['signed_means']=int(sign(windows)) if straight else ''
    t['straight_n']=len(straight)
    t['signed_episodes']=sum(int(r['all_four']) for r in straight) if straight else ''
    return t
def key(p,m):return p+'_'+m
def summarize(test,val):
    scores=defaultdict(dict)
    for (p,m,i),a in val.items():
        scores[p,m][i]=mean(float(r['env_return'])+(0 if m=='ohenv' else float(r['agree_return'])) for r in a)
    selected={k:max(v,key=lambda i:(v[i],-i)) for k,v in scores.items()}
    write('selection.csv',[dict(condition=key(p,m),seed=i,return_mean=v,chosen=int(selected[p,m]==i)) for (p,m),vs in scores.items() for i,v in vs.items()])
    per=[];totals=[];short=[];long=[]
    for p,m in sorted(set((p,m) for p,m,i in test)):
        idx=[-1] if m=='dc' else list(range(12))
        for u in ['all',*task.USERS]:
            sub=[[r for r in test[p,m,i] if u=='all' or r['user']==u] for i in idx]
            stages=[]
            for i,s in zip(idx,sub):
                info=stats(s)
                per.append(dict(condition=key(p,m),user=u,seed=i,**info))
                if u=='straight':stages.append(info['signed_means'])
            totals.append(dict(condition=key(p,m),user=u,n_seeds=len(idx) if m!='dc' else 0,seeds_signed=sum(stages) if stages and m!='dc' else '',**stats(sum(sub,[]))))
            if (p,m) in selected or m=='dc':
                i=selected.get((p,m),-1)
                pool=sub[idx.index(i)]
                for dest,a in ((short,[r for r in pool if int(r['index'])<15]),(long,pool)):
                    dest.append(dict(condition=key(p,m),user=u,seed=i,**stats(a)))
    for f,a in [('per_seed',per),('summary',totals),('selected_15',short),('selected_60',long)]:
        write(f+'.csv',a)
    return totals
def paired(test):
    by={key(p,m):np.array([[int(r['scene']) for r in test[p,m,i]] for i in range(12)]) for p,m,j in test if j==0}
    assert all(np.array_equal(a,np.broadcast_to(by['v4_oh'][0],a.shape)) for a in by.values())
    mats={(key(p,m),v):np.array([[int(r[v]) for r in test[p,m,i]] for i in range(12)]) for p,m,j in test if j==0 for v in ('success','collision','clean')}
    pairs=[('belief_oh','env_ohenv'),('scaled_oh','env_ohenv'),('belief_oh','scaled_oh'),('v4_oh','v4_ohenv'),('v4_cancel','v4_local'),('v4_cancel','v4_oh'),('without_cancel','without_local'),('without_cancel','without_oh'),('amplitude_oh','v4_oh'),('amplitude_ohenv','v4_ohenv')]
    pairs.extend([('without_'+m,'v4_'+m) for m in ('oh','ohenv','cancel','td3','local')])
    if 'scaled_cancel' in by:
        pairs.extend([('scaled_cancel','scaled_'+x) for x in ('oh','local','td3')])
        pairs.extend([('scaled_'+x,'v4_'+x) for x in ('oh','local','td3','cancel')])
        pairs.append(('env_ohenv','v4_ohenv'))
    outrows=[]
    signs=np.array(list(product([-1,1],repeat=12)))
    for u,cols in [('all',slice(None)),('straight',slice(120,180))]:
        rng=np.random.default_rng(53204)
        # Bootstrap paired seeds and resample scenarios within each user stratum.
        w=rng.multinomial(12,[1/12]*12,size=10000).astype(float)
        h=np.concatenate([rng.multinomial(60,[1/60]*60,size=10000) for _ in range(4 if u=='all' else 1)],1).astype(float)
        for a,b in pairs:
            for v in ['success','collision','clean']:
                x=(mats[a,v]-mats[b,v])[:,cols]
                delta=x.sum(1)
                raw=(abs(signs@delta)>=abs(delta.sum())).mean()
                outcomes=np.einsum('ij,ij->i',w,h@x.T)*100/x.size
                lo,hi=np.quantile(outcomes,[.025,.975])
                outrows.append(dict(first=a,second=b,user=u,metric=v,n=x.size,delta_pp=100*x.mean(),lo=lo,hi=hi,
                         first_only=int((x==1).sum()),second_only=int((x==-1).sum()),positive_seeds=int((delta>0).sum()),
                         negative_seeds=int((delta<0).sum()),tie_seeds=int((delta==0).sum()),p_signflip_unadjusted=raw))
    write('paired.csv',outrows)
if __name__=='__main__':
    data,valid=load('--core' in sys.argv)
    print('checked test',sum(map(len,data.values())),'validation',sum(map(len,valid.values())))
    t=summarize(data,valid)
    for r in t:
        if r['user']=='straight':print(r['condition'],r['success'],r['collision'],r['clean'],r['seeds_signed'],[round(r[f'D{i}'],3) for i in range(1,5)])
    paired(data)
