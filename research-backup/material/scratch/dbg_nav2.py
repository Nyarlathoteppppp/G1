import sys, numpy as np, cv2
from realtime.simulation.closed_loop import *
from realtime.simulation.world import SCENES
from realtime.visualization.plan_view import local_view, PlanView
from realtime.navigation.navigator import fill_pinholes
sim = ClosedLoop(SCENES[sys.argv[1]](), RunConfig(0, float(sys.argv[2])))
P='/tmp/claude-0/s/952302915169/scratchpad/'; done=[0]
c=sim.core; orig=c.nav.plan_global
def pg(now,grid,loc,Ti,T,start):
    before=c.nav._last_plan; orig(now,grid,loc,Ti,T,start)
    if c.nav._last_plan==before or done[0]: return
    st,es,o=grid.snapshot(grid.make_patch(-1,loc,Ti),T,[c.nav.goal.position])
    ij=np.floor((start-o)/grid.cell).astype(int)
    if c.nav._path is None:
        done[0]=1
        v=PlanView(st,o,grid.cell,6,es); v.disc(start,.25,(200,80,0),2); v.disc(c.nav.goal.position,.2,(0,160,0))
        cv2.imwrite(P+'dbg_nav.png',v.img); print('t',now,'grid',st.shape,o,'start',start,'cell',ij,'esdf',es[ij[1],ij[0]],'expanded',c.nav.stats)
        np.savez(P+'fail_grid.npz',state=st,esdf=es,origin=o,start=start,goal=c.nav.goal.position)
        print(st[ij[1]-5:ij[1]+6,ij[0]-5:ij[0]+6][::-1])
c.nav.plan_global=pg
r=sim.run(); print(r['mode'],r['time_s'])
