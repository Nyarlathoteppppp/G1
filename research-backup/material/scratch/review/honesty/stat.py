import json, numpy as np
from math import comb
from scipy import stats
def rows(f): return [json.loads(x) for x in open(f)]
C=rows('md/eval_crossing.jsonl'); C3=rows('md/eval_crossing3.jsonl'); O=rows('md/eval.jsonl')
def get(R,u,d): return {r['seed']:r for r in R if r['usage']==u and r['delay']==d}
A=get(C,'none',0.0)|get(C3,'none',0.0); B=get(C,'reference',0.7)|get(C3,'reference',0.7)
print('paired seeds',len(A),len(B))
ct=lambda r: bool(r['collisions'])
print('contact none',sum(map(ct,A.values())),'ref',sum(map(ct,B.values())))
b=sum(ct(B[s]) and not ct(A[s]) for s in A); c=sum(ct(A[s]) and not ct(B[s]) for s in A)
print('discordant contact ref-only',b,'none-only',c)
fb=sum(B[s]['fallen'] and not A[s]['fallen'] for s in A); fc=sum(A[s]['fallen'] and not B[s]['fallen'] for s in A)
print('fallen none',sum(r['fallen'] for r in A.values()),'ref',sum(r['fallen'] for r in B.values()),'discordant',fb,fc)
# power: smallest number of one-sided discordant pairs giving p<0.05
for k in range(1,9): print(k,'discordant all one way p=',2*0.5**k)
print('Clopper-Pearson 95% of 2/40',stats.binomtest(2,40).proportion_ci(method='exact'))
print('ref contact 4/40 CI',stats.binomtest(4,40).proportion_ci(method='exact'),'none 2/40',stats.binomtest(2,40).proportion_ci(method='exact'))
for name,R0,seeds in (('30 new',C3,range(10,40)),('first 10',C,range(10))):
    a,bb=get(R0,'none',0.0),get(R0,'reference',0.7)
    d=np.array([bb[s]['time_s']-a[s]['time_s'] for s in seeds])
    both=np.array([bb[s]['time_s']-a[s]['time_s'] for s in seeds if a[s]['success'] and bb[s]['success']])
    print(name,'all pairs median',np.median(d),'both success n',len(both),'median',np.median(both),'mean',both.mean().round(2),'quantiles',np.percentile(both,[0,10,25,50,75,90,100]).round(1),'share |d|<=0.1',(np.abs(both)<=0.1).mean().round(2))
    print('   median none(success)',np.median([a[s]['time_s'] for s in seeds if a[s]['success']]),'ref(success)',np.median([bb[s]['time_s'] for s in seeds if bb[s]['success']]), 'none all',np.median([a[s]['time_s'] for s in seeds]))
    print('   wilcoxon',stats.wilcoxon(both).pvalue if (both!=0).any() else None, sorted(both.round(1).tolist()))
print('--- office paired time reference - none')
a=get(O,'none',0.0)
for d in (0.2,0.7,1.2):
    r=get(O,'reference',d); x=np.array([r[s]['time_s']-a[s]['time_s'] for s in range(10)]); print(d,x.round(1).tolist(),'median',np.median(x).round(2),'mean',x.mean().round(2))
print('--- office follower time paired with none on the runs they finished')
for u in ('hold','arrival','reanchored','checked'):
    for d in (0.2,0.7,1.2):
        r=get(O,u,d); s=[k for k in r if r[k]['success']]
        if s: print(u,d,'n',len(s),'median follower',np.median([r[k]['time_s'] for k in s]),'none on the same starts',np.median([a[k]['time_s'] for k in s]),'median over all with timeouts=120',np.median([r[k]['time_s'] if r[k]['success'] else 120 for k in r]))
print('--- contact runs against delay')
for u in ('hold','arrival','reanchored','checked'):
    print(u,[sum(ct(r) for r in get(C,u,d).values()) for d in (0.2,0.7,1.2)])
tot=[sum(ct(r) for u in ('hold','arrival','reanchored','checked') for r in get(C,u,d).values()) for d in (0.2,0.7,1.2)]
print('all four',tot,'of 40; Fisher 0.2 v 0.7',stats.fisher_exact([[tot[0],40-tot[0]],[tot[1],40-tot[1]]])[1],'0.2 v 1.2',stats.fisher_exact([[tot[0],40-tot[0]],[tot[2],40-tot[2]]])[1])
t3=[sum(ct(r) for u in ('hold','arrival','checked') for r in get(C,u,d).values()) for d in (0.2,0.7,1.2)]
print('without reanchored',t3,'of 30; Fisher 0.2 v 1.2',stats.fisher_exact([[t3[0],30-t3[0]],[t3[2],30-t3[2]]])[1])
suc=[sum(r['success'] for u in ('hold','arrival','reanchored','checked') for r in get(C,u,d).values()) for d in (0.2,0.7,1.2)]
print('success by delay',suc,stats.fisher_exact([[suc[0],40-suc[0]],[suc[2],40-suc[2]]])[1])
