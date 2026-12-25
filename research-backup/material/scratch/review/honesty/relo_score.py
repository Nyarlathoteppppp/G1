import sys, json, time
from pathlib import Path
from realtime.benchmarks import relocalisation as R
work=Path(sys.argv[1]); name=sys.argv[2]; m=int(sys.argv[3]); walks=int(sys.argv[4])
t=time.time(); rows=R._score((work,name,m,walks)); (work/f"score_{name}_{m}.json").write_text(json.dumps(rows))
W=[r for r in rows if r['answer'] and not r['answer'][0]]
print(name,m,len(rows),'s',round(time.time()-t,1),'plain right/wrong',sum(r['plain'] is True for r in rows),sum(r['plain'] is False for r in rows),
      'checked',sum(r['checked'] is True for r in rows),sum(r['checked'] is False for r in rows),'walk right/wrong/unknown',sum(bool(r['answer'] and r['answer'][0]) for r in rows),len(W),sum(r['answer'] is None for r in rows))
for r in W: print('   WRONG WALK',r)
