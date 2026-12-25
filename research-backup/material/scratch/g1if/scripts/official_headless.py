"""Run the untouched official deploy_mujoco.py with a stub viewer (no display) for N steps and compare with G1Walker."""
import sys, types, time, runpy
root, here = sys.argv[1], sys.argv[2]; N = 5000
sys.path.insert(0, root); sys.path.insert(0, here)
import numpy as np, mujoco
cap = {}
class V:
    def __init__(s, m, d): s.m, s.d, s.n, s.log = m, d, 0, []; cap["v"] = s
    def __enter__(s): return s
    def __exit__(s, *a): return False
    def is_running(s): return s.n < N
    def sync(s): s.n += 1; s.log.append(s.d.qpos.copy())
vm = types.ModuleType("mujoco.viewer"); vm.launch_passive = V; sys.modules["mujoco.viewer"] = vm; mujoco.viewer = vm
time.sleep = lambda *_: None
sys.argv = ["deploy_mujoco.py", "g1.yaml"]
runpy.run_path(root + "/deploy/deploy_mujoco/deploy_mujoco.py", run_name="__main__")
off = np.array(cap["v"].log); print("official: steps", len(off), "end qpos[:7]", np.round(off[-1][:7], 4), "min z", off[:, 2].min())
from g1_sim import G1Walker, LEG_Q0
w = G1Walker(root + "/resources/robots/g1_description/scene.xml", root + "/deploy/pre_train/g1/motion.pt")
w.d.qpos[w.qa] = 0; mujoco.mj_forward(w.m, w.d)        # the official script starts from qpos0 (all joints 0), not from the default pose
me = []
for _ in range(N): w.substep((0.5, 0, 0)); me.append(w.d.qpos.copy())
me = np.array(me); print("G1Walker: end qpos[:7]", np.round(me[-1][:7], 4))
for t in (0.1, 0.5, 1, 2, 5, 10): i = int(t / 0.002) - 1; print(f"  t={t}s |dq|max={abs(off[i]-me[i]).max():.2e}")
