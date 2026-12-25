import sys; sys.path.insert(0,'/home/user/G1')
import numpy as np
from types import SimpleNamespace
from realtime.tests.test_safety_and_planner import Room
from realtime.navigation.navigator import Goal, LocalNavigator, Mode, NavigatorConfig
from realtime.runtime.messages import Guidance, LocalView
def run(room, start, creep=(0,0,0)):
    nav, yaw, w, goal = LocalNavigator(NavigatorConfig()), start, 0.0, Goal(1, np.zeros(2), 0.0)
    view = LocalView(0.0, room.state, np.zeros(room.state.shape, np.float32), room.esdf(), room.origin, SimpleNamespace(cell=room.cell, moving_speed=0.35), [])
    lo=9
    for k in range(80):
        nav.accept(Guidance(0.1*k, np.eye(4), goal, np.array([[0.0,0.0],[0.05,0.0]])))
        T=np.eye(4); T[:2,:2]=[[np.cos(yaw),-np.sin(yaw)],[np.sin(yaw),np.cos(yaw)]]
        out=nav.step(0.1*k, view, T, np.array([0,0,w]), 0.15)
        if out.mode is Mode.ARRIVED: return k*.1, yaw, lo
        lo=min(lo,out.clearance)
        w+=(out.command[2]-w)*.5; yaw+=.1*w
    return None, yaw, lo
for x in (.45,.5,.55,.6):
    for y in (.2,.25,.3,.35,.4):
        room=Room().box(x,y,x+.1,y+.1).box(x,-y-.1,x+.1,-y)
        print(f"posts at x {x} y +-{y}", ' '.join(f"start {s}: {'ok %.1f s'%r[0] if r[0] is not None else 'STUCK'} yaw {r[1]:.2f} clear {r[2]:.2f} |" for s in (-1.0,.7,.4) for r in [run(room,s)]))
