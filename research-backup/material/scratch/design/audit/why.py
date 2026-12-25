import sys
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/design/audit"); from common import *
import bench2 as B2, hybrid as H
from realtime.benchmarks import encounters as E
from realtime.navigation import navigator as N
from realtime import _core
S = [tuple(x) for x in np.load(A + "starts_crossing.npy")]; E._starts = lambda scene, n: S
seed, noise, at = int(sys.argv[1]), int(sys.argv[2]), [float(x) for x in sys.argv[3].split(",")]; now = [0.0]; real = _core.plan_local; T = []
class C:                                      # the module as the navigator sees it
    def __getattr__(self, k): return getattr(_core, k)
    def plan_local(self, grid, pose, velocity, field, moving, ref, limit, distance, heading, config, age):
        r = real(grid, pose, velocity, field, moving, ref, limit, distance, heading, config, age)
        if any(abs(now[0] - x) < .051 for x in at):
            config.explain = True; e = real(grid, pose, velocity, field, moving, ref, limit, distance, heading, config, age); config.explain = False
            tb = np.array([list(row) for row in e.table]); o = np.argsort(tb[:, 3])
            print("t", round(now[0], 2), "pose", np.round(pose, 2), "limit", round(limit, 2), "goal distance", round(distance, 2), "min_speed", config.min_speed, "admissible", e.admissible, "of", e.candidates)
            print("   vx vy wz | score goal heading clear miss min_clear risk dyn"); print("\n".join("   " + " ".join(f"{z:6.2f}" for z in tb[i]) for i in o[:4]))
            m = o[np.hypot(tb[o, 0], tb[o, 1]) > .1][:4]; print("   best that move:"); print("\n".join("   " + " ".join(f"{z:6.2f}" for z in tb[i]) for i in m))
        return r
N._core = C()
class K(H.Real):
    def __call__(self, t, *a): now[0] = t; return super().__call__(t, *a)
r = B2.run("crossing", seed, B2.FULL, noise=noise, trace=T, hook=K(seed, noise), live=H.Live)
print(seed, noise, r["mode"], r["time_s"], r["path_m"], "stood", round(float((np.hypot(r["log"][:, 4], r["log"][:, 5]) < .05).sum() * .1), 1), "body", r["body"], r["t_body"])
z = [x for x in T if x["t"] > 36]; print("path at the end", None if not z or z[-1]["out"].global_path is None else np.round(z[-1]["out"].global_path[-3:], 2).tolist(), "goal radius", N.NavigatorConfig().goal_radius, "final speed", N.NavigatorConfig().final_speed)
