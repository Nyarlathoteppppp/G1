"""H3: like H2 with pictures and the project's stand-in detector. The robot never moves; the thing is in another room of the office scene."""
import copy, sys, time
from types import SimpleNamespace
import numpy as np
from realtime.config import g1
from realtime.runtime.core import RealtimeCore
from realtime.sensors.camera_file import named_camera
from realtime.simulation import world
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.sensors import SimCamera
from realtime.simulation.synthetic import walk
from realtime.semantic_memory.depth import ViewConfig
hold = sys.argv[1]                              # takeover: the operator touches the remote 8 s after the order and lets go again
w = world.office()
data = walk(w, 11.3, speed=0.5, stand=1000.0, seed=3, points=5000)
L, a = 10.0, 1.0
rows = data.imu[(data.imu[:, 0] >= a) & (data.imu[:, 0] < a + L)]
scans = [s for s in data.scans if a < s.t_end <= a + L + 1e-6]
R0, p0 = data.truth[-1][:3, :3], data.truth[-1][:3, 3]
history = SimpleNamespace(at=lambda t: (np.repeat(R0[None], len(t), 0), np.repeat(p0[None], len(t), 0)))
scene, walkers = w.scene()
cam = SimCamera(named_camera("forward", (320, 240)), np.random.default_rng(0))
sim = SimpleNamespace(fault=lambda k: None, history=history, camera=cam, scene=scene, world=w, walker_ids=walkers, robot=SimpleNamespace(t=0.0))
core = RealtimeCore(g1.core_config())
core.map.look_with(SimDetector(DetectorConfig((0.5, 0.05), 0.15, looks_like={"carton": "extinguisher"}), 0, ViewConfig(patch=16)).attach(sim))
core.on_imu(data.imu[data.imu[:, 0] < a])
t_go, armed, n, wall, was, modes = None, False, 0, time.time(), None, []
while time.time() - wall < 280 and not (core.map.search is not None and core.map.search.done):
    k = 0
    for i, s in enumerate(scans):
        j = int(np.searchsorted(rows[:, 0], s.t_end + 0.012))
        b = rows[k:j].copy(); b[:, 0] += n * L; k = j
        core.on_imu(b); c = copy.copy(s); c.t0 += n * L; c.t_end += n * L
        if i % 5 == 0: core.offer_image(0, cam.model, cam.capture(scene, history, 0.0)[0], c.t_end - 0.03)
        core.on_scan(c); now = c.t_end + 0.02; sim.robot.t = now
        core.background(now); o = core.plan(now)
        if o is not None: core.commit(o, now)
        g = core.guard(now + 0.005, remote_active=hold == "takeover" and t_go is not None and 8.0 < now - t_go < 8.5, executed=False)
        if t_go is None and now > 4.0 and core.map.packet is not None: t_go = now; core.map.find("extinguisher", now)
        if t_go is not None and not armed and now - t_go > 0.6: armed = core.safety.arm(now)
        if core.map.search is not None and g.state.value != was: was = g.state.value; print(f"{now - t_go:6.1f} s gate {was}", flush=True)
        if core.map.search is not None and core.map.search.done: break
    b = rows[k:].copy(); b[:, 0] += n * L; core.on_imu(b); n += 1
s = core.map.search
print(f"{now - t_go:6.1f} s search: {s.state.value} | pictures {core.map.semantics.pictures} answers {core.map.semantics.answers} | log")
for t, x in s.log: print(f"   {float(t):6.1f}  {x}")
print("position of the robot", np.round(core.body_pose_map()[:2, 3], 2), "| thing really at", w.items[-1].center[:2], "| gate", core.safety.state.value, "| frontiers put aside", len(core.map.planner._visited), f"| wall {time.time() - wall:.0f} s")
