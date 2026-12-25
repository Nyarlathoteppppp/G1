"""How many random false-obstacle cells break A* at radius 30 cm? ORIGINAL clearance()+astar(). SYNTHETIC 8 x 4 m open floor, goal 6 m away."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/src']
import numpy as np; from planner import clearance, astar
rng=np.random.default_rng(0); h,w=80,160
for rad in (300,200):
    o=[]
    for p in (.0005,.001,.002,.003,.005,.0075,.01,.015,.02,.03):
        ok=0; N=60
        for _ in range(N):
            g=rng.random((h,w))>=p; g[36:44,16:24]=True; g[36:44,136:144]=True; d=clearance(g); ok+=bool(astar(d,rad,(40,20),(40,140)))
        o.append((100*p,round(ok/N,2)))
    print(f'radius {rad} mm: (false cell %, P[path exists])',o)
