import json,sys,collections,re
h=json.load(open(sys.argv[1]))
meta=h.pop('__metadata__',{})
for k,v in meta.items():
    try:
        v=json.loads(v)
    except Exception: pass
    print('META',k,json.dumps(v,ensure_ascii=False,indent=1) if isinstance(v,(dict,list)) else v)
SZ=dict(F32=4,BF16=2,F16=2,F64=8,I64=8,I32=4,U8=1,BOOL=1,I8=1)
def n(s):
    r=1
    for x in s: r*=x
    return r
tot=collections.Counter(); par=collections.Counter()
grp=collections.defaultdict(lambda: collections.Counter())
for k,t in h.items():
    b=t['data_offsets'][1]-t['data_offsets'][0]
    assert b==n(t['shape'])*SZ[t['dtype']],k
    tot[t['dtype']]+=b; par[t['dtype']]+=n(t['shape'])
    parts=k.split('.')
    g='.'.join(re.sub(r'^\d+$','*',p) for p in parts[:3])
    grp[g][t['dtype']]+=b
    grp[g]['n']+=1
print('tensors',len(h))
print('total bytes',{k:round(v/1e9,3) for k,v in tot.items()},'params(M)',{k:round(v/1e6,1) for k,v in par.items()})
for g,c in sorted(grp.items(), key=lambda x:-sum(v for k,v in x[1].items() if k!='n')):
    print(g,{k:(v if k=='n' else round(v/1e6,2)) for k,v in c.items()})
