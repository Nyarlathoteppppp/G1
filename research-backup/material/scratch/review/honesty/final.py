import json, numpy as np, re
from math import comb
S='/tmp/claude-0/s/952302915169/scratchpad/'
def rows(f): return [json.loads(x) for x in open(S+f) if x.startswith('{')]
O,C,C3,T=rows('md/eval.jsonl'),rows('md/eval_crossing.jsonl'),rows('md/eval_crossing3.jsonl'),rows('md/tune.jsonl')
def fisher(a,n,b,m):
    N,K=n+m,a+b; p0=comb(n,a)*comb(m,b)/comb(N,K); p=0
    for i in range(max(0,K-m),min(n,K)+1):
        q=comb(n,i)*comb(m,K-i)/comb(N,K)
        if q<=p0*(1+1e-9): p+=q
    return p
print('A falls crossing')
for u in ('none','hold','arrival','reanchored','checked','reference'):
    r=[x for x in C if x['usage']==u]
    print(' ',u,'runs',len(r),'success',sum(x['success'] for x in r),'contact',sum(bool(x['collisions']) for x in r),'fallen',sum(x['fallen'] for x in r),
          'per delay contact/fallen',[(d,sum(bool(x['collisions']) for x in r if x['delay']==d),sum(x['fallen'] for x in r if x['delay']==d)) for d in sorted({x['delay'] for x in r})])
for u in ('none','reference'):
    r=[x for x in C3 if x['usage']==u]; print('  30 new',u,'success',sum(x['success'] for x in r),'contact',[(x['seed'],x['fallen'],x['mode']) for x in r if x['collisions']],'fallen',sum(x['fallen'] for x in r))
allref=[x for x in C+C3 if x['usage']=='reference']; alln=[x for x in C+C3 if x['usage']=='none']
a,b=sum(x['fallen'] for x in allref),sum(x['fallen'] for x in alln); print('  all reference fallen',a,'/',len(allref),'none',b,'/',len(alln),'fisher',round(fisher(a,len(allref),b,len(alln)),3))
print('  office falls',sum(x['fallen'] for x in O))
print('B research idea row 14: contact runs of the four direct usages by delay')
F=[x for x in C if x['usage'] in ('hold','arrival','reanchored','checked')]
for d in (0.2,0.7,1.2):
    r=[x for x in F if x['delay']==d]; q=[x for x in r if x['usage']!='reanchored']
    print('  ',d,'contact',sum(bool(x['collisions']) for x in r),'/',len(r),'success',sum(x['success'] for x in r),'without reanchored',sum(bool(x['collisions']) for x in q),'/',len(q),
          'first contact speed<=0.1',sum(1 for x in r if x['collisions'] and x['collisions'][0]['speed']<=0.1),'approach<=0',sum(1 for x in r if x['collisions'] and x['collisions'][0]['approach']<=0))
cnt=lambda d,sel:sum(bool(x['collisions']) for x in F if x['delay']==d and sel(x))
print('  fisher all 0.2 vs 1.2',round(fisher(cnt(.2,lambda x:1),40,cnt(1.2,lambda x:1),40),3),'without reanchored',round(fisher(cnt(.2,lambda x:x['usage']!='reanchored'),30,cnt(1.2,lambda x:x['usage']!='reanchored'),30),3))
s=lambda d:sum(x['success'] for x in F if x['delay']==d); print('  success fisher',round(fisher(s(.2),40,s(1.2),40),3))
print('  per cell contact share',{(u,d):sum(bool(x['collisions']) for x in F if x['usage']==u and x['delay']==d) for u in ('hold','arrival','reanchored','checked') for d in (.2,.7,1.2)})
print('  checked 1.2 s first-contact speeds',[x['collisions'][0]['speed'] for x in F if x['usage']=='checked' and x['delay']==1.2 and x['collisions']])
walk={(u,d):sum(1 for x in F if x['usage']==u and x['delay']==d and any(c['speed']>0.1 and c['approach']>0.1 for c in x['collisions'])) for u in ('hold','arrival','reanchored','checked') for d in (.2,.7,1.2)}
print('  runs in which the robot itself walked into somebody (speed and approach > 0.1)',walk)
print('C medians office')
base={x['seed']:x for x in O if x['usage']=='none'}
for u in ('hold','arrival','reanchored','checked'):
    for d in (.2,.7,1.2):
        r=[x for x in O if x['usage']==u and x['delay']==d]; ok=[x for x in r if x['success']]
        print('  ',u,d,'arrived',len(ok),'median of arrivals',round(float(np.median([x['time_s'] for x in ok])),1) if ok else None,'none on the same starts',round(float(np.median([base[x['seed']]['time_s'] for x in ok])),1) if ok else None,
              'time-outs',sum(x['time_s']>=119.9 for x in r),'median with failures as 120',round(float(np.median([x['time_s'] if x['success'] else 120. for x in r])),1),'reached goal',sum(x['mode']=='arrived' for x in r))
print('D crossing reached goal',{u:sum(x['mode']=='arrived' for x in C if x['usage']==u) for u in ('none','hold','arrival','reanchored','checked','reference')})
print('E tuning: delay',{x['delay'] for x in T},'scene',{x['scene'] for x in T},'seeds',sorted({x['seed'] for x in T}))
for u in ('hold','arrival','reanchored','checked'): print('  ',u,{L:(sum(x['success'] for x in T if x['usage']==u and x['lookahead']==L),sum(bool(x['collisions']) for x in T if x['usage']==u and x['lookahead']==L)) for L in sorted({x['lookahead'] for x in T if x['usage']==u})})
print('  lookahead used in the tables',{u:{x['lookahead'] for x in O+C if x['usage']==u} for u in ('hold','arrival','reanchored','checked')})
print('F age p50/max', {d:(round(float(np.median([x['prediction_age_s_p50_max'][0] for x in O if x['delay']==d and x['usage'] in ('hold','arrival','reanchored')])),2),max(x['prediction_age_s_p50_max'][1] for x in O if x['delay']==d and x['usage'] in ('hold','arrival','reanchored'))) for d in (.2,.7,1.2)})
R=json.load(open(S+'relo2/score.json')); R=R if isinstance(R,list) else R.get('rows',R)
print('G relocalisation rows',len(R),'keys',list(R[0].keys()) if isinstance(R,list) else list(R.keys())[:10])
