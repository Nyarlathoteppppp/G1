import json, numpy as np
from collections import defaultdict
from math import comb
def rows(f): return [json.loads(x) for x in open(f)]
C=rows('md/eval_crossing.jsonl'); C3=rows('md/eval_crossing3.jsonl'); O=rows('md/eval.jsonl')
print('--- prediction age p50/max by delay (first follower rows)')
for sc,R in (('office',O),('crossing',C)):
    for d in (0.2,0.7,1.2):
        for u in ('hold','reference','checked'):
            a=[r['prediction_age_s_p50_max'] for r in R if r['delay']==d and r['usage']==u]
            us=[r['usable'] for r in R if r['delay']==d and r['usage']==u and r['usable'] is not None]
            print(sc,d,u,'median of p50',np.median([x[0] for x in a]),'max',max(x[1] for x in a),'usable mean',round(np.mean(us),3) if us else None)
print('--- falls per usage, crossing')
tab=defaultdict(lambda:[0,0,0,0])
for r in C:
    t=tab[(r['usage'])]; t[0]+=1; t[1]+=bool(r['collisions']); t[2]+=bool(r['fallen']); t[3]+=r['mode']=='arrived'
for k,v in tab.items(): print(k,'runs %d contact %d fallen %d reached goal %d'%tuple(v))
print('--- contact speed at first contact / max speed over contacts of the run, followers in crossing')
sp=[];mx=[]
by=defaultdict(list)
for r in C:
    if r['usage'] in ('none','reference') or not r['collisions']: continue
    s0=r['collisions'][0]['speed']; m=max(c['speed'] for c in r['collisions'])
    who={c['what'] for c in r['collisions']}
    by[(r['usage'],r['delay'])].append((s0,m,r['collisions'][0]['approach'],sorted(who)))
    sp.append(s0);mx.append(m)
sp=np.array(sp);mx=np.array(mx)
print('contact runs',len(sp),'first contact speed quantiles',np.percentile(sp,[0,25,50,75,100]),'share >0.1',(sp>0.1).mean(),'share max>0.1',(mx>0.1).mean(), 'n max<=0.1',(mx<=0.1).sum())
for k in sorted(by): print(k,by[k])
