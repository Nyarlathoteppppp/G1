import json,sys
for f in sys.argv[1:]:
    t=open(f).read(); i=t.index('\n{\n') if '\n{\n' in t else 0
    print('##',f.split('/')[-1]); print(t[:i])
    r=json.loads(t[i:]); print({k:v for k,v in r.items() if k not in('events','control','mapping','log')})
    for n in('control','mapping'):
        if n in r: print(n,{k:[v['p50'],v['p95'],v['p99'],v['max']] for k,v in r[n]['stages_ms'].items()}, r[n].get('events'))
