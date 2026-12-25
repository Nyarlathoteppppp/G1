import sys, numpy as np, json
from realtime.simulation import closed_loop as cl
old = cl.ClosedLoop._background
def bg(self):
    old(self)
    if self.robot.t > 14 or round(self.robot.t * 5) % 3: return
    p = self.core.map.planner; n = self.core.front.last_nav; q = self.robot.pose()
    print(f"t={self.robot.t:5.2f} pose={np.round(q,2)} cmd={np.round(self.robot.command,2)} state={self.core.safety.state.value} search={self.search.state.value if self.search else None} goal={p.goal and p.goal.id} frontiers={[(np.round(f.point,2).tolist(), f.cells) for f in p.frontiers]} visited={[np.round(v,2).tolist() for v in p._visited]} cur={p._frontier} path={None if p.path is None else (len(p.path), np.round(p.path[-1],2).tolist())} exh={p.exhausted} note={n.note if n else ''} mode={n.mode.value if n else ''} nav={self.core.front.nav._recoveries}")
cl.ClosedLoop._background = bg
sys.argv = ["x", sys.argv[1], "0"]
import runpy
runpy.run_path("/tmp/claude-0/s/952302915169/scratchpad/review2/nav/hall_search.py")
