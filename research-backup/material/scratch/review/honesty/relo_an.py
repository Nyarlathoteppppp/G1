import json, sys, numpy as np
R=json.load(open(sys.argv[1]))
for s in ('places','places_changed'):
    g=[r for r in R if r['set']==s]
    print(s,len(g),'plain acc',sum(r['plain'] is not None for r in g),'right',sum(r['plain'] is True for r in g),'wrong',sum(r['plain'] is False for r in g),
      '| checked acc',sum(r['checked'] is not None for r in g),'right',sum(r['checked'] is True for r in g),'wrong',sum(r['checked'] is False for r in g),
      '| walk right',sum(bool(r['answer'] and r['answer'][0]) for r in g),'wrong',sum(bool(r['answer'] and not r['answer'][0]) for r in g),'unknown',sum(r['answer'] is None for r in g))
    print('  ms median',round(np.median([r['ms'] for r in g])),'max',round(max(r['ms'] for r in g)),'near<1',sum(r['near']<1 for r in g),'none visible',sum(r['near']>90 for r in g),'near_way>90',sum(r['near_way']>90 for r in g))
    # by number of places in the walk
    print('  way lengths',{k:sum(r['way']==k for r in g) for k in (1,2,3,4)})
    unk=[r for r in g if r['answer'] is None]
    print('  unknown: never in mapped part',sum(r['near_way']>90 for r in unk),'start none visible',sum(r['near']>90 for r in unk))
