import json, sys, numpy as np
R=[json.loads(x) for x in open(sys.argv[1])]
for t in ('new','again','moved','fresh'):
    g=sorted([r for r in R if r['task']==t],key=lambda r:r['seed'])
    ok=[r for r in g if r['success']]
    print('==',t,len(g),'ok',len(ok),'dur med/max',np.median([r['duration_s'] for r in ok]),max(r['duration_s'] for r in ok),'path med',np.median([r['path_m'] for r in ok]),'err max',max(r['error_m'] for r in ok),'coll',sum(bool(r['collisions']) for r in g))
    for r in g:
        print('  seed',r['seed'],'start',r['start'],'ok',r['success'],'state',r['state'],'time',r['time_s'],'dur',r['duration_s'],'path',r['path_m'],'err',r['error_m'],'gap',r['robot_to_thing_m'],'ruled',r['ruled_out'],'things',r['things'],'score',r['score'],'maperr',r['map_error_cm'],'coll',r['collisions'],'fallen',r['fallen'])
