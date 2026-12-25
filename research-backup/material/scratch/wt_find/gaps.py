import sys, json
rows=[json.loads(l) for l in open(sys.argv[1]) if l.startswith('{')]
lim=float(sys.argv[2]) if len(sys.argv)>2 else 15
for r in rows:
    log=r['log'] or []
    end=[[r['duration_s'] or r['time_s']-2.5,'(end)']]
    L=log+end
    for (t0,a),(t1,b) in zip(L,L[1:]):
        if t1-t0>=lim: print(f"{r['task']:6s}{r['seed']:2d}  {t0:6.1f} -> {t1:6.1f}  {t1-t0:6.1f} s   {a[:95]}   ==> {b[:70]}")
