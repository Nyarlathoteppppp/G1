import json, sys, numpy as np
from collections import defaultdict
for f in sys.argv[1:]:
    rows=[json.loads(x) for x in open(f)]
    print("=====",f,len(rows))
    g=defaultdict(list)
    for r in rows: g[(r['scene'],r['model'],r['usage'],r['delay'],r['lookahead'])].append(r)
    for k in sorted(g,key=str):
        v=g[k]; ok=[r for r in v if r['success']]
        print(k,'n',len(v),'arr',len(ok),'contact',sum(bool(r['collisions']) for r in v),'fallen',sum(bool(r['fallen']) for r in v),
              't50',round(np.median([r['time_s'] for r in ok]),1) if ok else None,'modes',{m:sum(r['mode']==m for r in v) for m in {r['mode'] for r in v}},
              'seeds',sorted(r['seed'] for r in v),'maxt',max(r['time_s'] for r in v))
