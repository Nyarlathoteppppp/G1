import sys, json, numpy as np
from realtime.benchmarks import model_delay as md
from realtime.benchmarks.closed_loop_batch import start_poses
from realtime.simulation import closed_loop as cl
if __name__ == "__main__":
    usage, delay, seed = sys.argv[1], float(sys.argv[2]), int(sys.argv[3])
    start = start_poses("crossing", seed + 1)[seed]
    log = []
    step = cl.ClosedLoop.__init__
    keep = {}
    def init(self, *a, **k):
        step(self, *a, **k); keep["sim"] = self
        r = self.robot; old = r.step
        def s():
            old()
            if r._n % 40 == 0:
                q = r.data.qpos; w, x, y, z = q[3:7]
                log.append((r.t, q[0], q[1], q[2], np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))))
        r.step = s
    cl.ClosedLoop.__init__ = init
    row = md.one(("crossing", usage, delay, seed, start, "oracle", 0.3, None, 120.0, 1, None))
    print(json.dumps({k: row[k] for k in ("usage", "delay", "seed", "success", "mode", "time_s", "collisions", "fallen", "goal_distance_m")}))
    for a in log[-18:]: print("t %.2f  x %.2f y %.2f  pelvis height %.2f m  tilt %.0f deg" % a)
