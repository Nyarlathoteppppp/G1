import json, glob, re
def load(f):
    out={}
    for x in open(f):
        x=x.strip()
        if x.startswith('{"scene"') and '"start"' in x:
            r=json.loads(x); out.setdefault((r['scene'],r['seed']),(tuple(r['start']),r['success'],r.get('collisions'),r.get('fallen')))
    return out
files=['batch_office_a.txt','batch_office_b.txt','batch_office_c.txt','batch_crossing.txt','batch_crossing_valid.txt','batch_ledge.txt','b2_crossing.txt','b2_office.txt','b2_ledge.txt']
L={f:load(f) for f in files}
for f in files: 
    s=sorted(L[f]); print(f,len(s),'seeds',[k[1] for k in s],'ok',sum(L[f][k][1] for k in s))
E={f:load('md/'+f) for f in ('eval.jsonl','eval_crossing.jsonl','eval_crossing3.jsonl','tune.jsonl')}
for e,v in E.items():
    st={k:x[0] for k,x in v.items()}
    print('\n',e,len(st))
    for f in files:
        prev={x[0]:k for k,x in L[f].items()}
        hit=[(k[1],prev[s][1]) for k,s in st.items() if s in prev]
        if hit: print('   shares with',f,len(hit),'of',len(st),'(eval seed, earlier seed):',sorted(hit))
