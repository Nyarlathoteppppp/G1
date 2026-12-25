import json, numpy as np
S='/tmp/claude-0/s/952302915169/scratchpad/'
R=json.load(open(S+'relo2/score.json'))
print({k:type(v).__name__ for k,v in R[0].items()}, R[0])
for st in ('places','places_changed'):
    r=[x for x in R if x['set']==st]
    print(st,len(r),'plain',sum(x['plain'] is True for x in r),sum(x['plain'] is False for x in r),'checked',sum(x['checked'] is True for x in r),sum(x['checked'] is False for x in r),
          'walk',sum(bool(x['answer'] and x['answer'][0]) for x in r),sum(bool(x['answer'] and not x['answer'][0]) for x in r),sum(x['answer'] is None for x in r))
    u=[x for x in r if x['answer'] is None]
    print('   unknown walks',len(u),'start place sees no mapped keyframe',sum(x['near']>90 for x in u),'whole walk sees none',sum(x['near_way']>90 for x in u))
    out=[x for x in r if x['near']>90]
    print('   queries with no keyframe in sight',len(out),'plain accepted wrong',sum(x['plain'] is False for x in out),'right',sum(x['plain'] is True for x in out))
    w=[x for x in r if x['near_way']>90]; print('   walks that never see a mapped keyframe',len(w),'joined',sum(x['answer'] is not None for x in w))
F=[json.loads(x) for x in open(S+'fo/multi2.jsonl') if x.startswith('{')]
print('find rows',len(F),'collisions',sum(bool(x['collisions']) for x in F),'fallen',sum(x['fallen'] for x in F))
for x in F:
    if not x['success']:
        print(x['task'],x['seed'],'time',x['time_s'],'path',x['path_m'],'state',x['state'],'ruled out',x['ruled_out'])
        for a in x['log']: print('    ',a)
new=[x for x in F if x['task']=='new']; print('starts of new',{tuple(x['start']) for x in new})
again={x['seed']:x for x in F if x['task']=='again'}; fresh={x['seed']:x for x in F if x['task']=='fresh'}
k=[s for s in again if again[s]['success'] and fresh[s]['success']]
print('again vs fresh on the same seeds',len(k),np.median([again[s]['time_s'] for s in k]),np.median([fresh[s]['time_s'] for s in k]))
