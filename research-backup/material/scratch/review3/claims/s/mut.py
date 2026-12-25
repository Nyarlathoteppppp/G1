"""pytest plugin: switches features off before the tests are imported. MUT="p.w_change=0 m.min_moving_share=0 gaits=off released=off still=off walks=off starts=off" """
import os
from realtime import _core
P, M, other = {}, {}, set()
for kv in os.environ.get("MUT", "").split():
    k, v = kv.split("=")
    if k.startswith("p."): P[k[2:]] = float(v)
    elif k.startswith("m."): M[k[2:]] = float(v)
    else: other.add(k)
def sub(base, change):
    class C(base):
        def __init__(self):
            super().__init__()
            for k, v in change.items(): setattr(self, k, type(getattr(self, k))(v))
    C.__name__ = base.__name__; return C
if P:
    _core.LocalPlannerConfig = sub(_core.LocalPlannerConfig, P)
if M: _core.LocalMapConfig = sub(_core.LocalMapConfig, M)
real = _core.plan_local
def plan_local(*a, **k):
    if len(a) < 10 and "config" not in k: k["config"] = _core.LocalPlannerConfig()
    if "released" in other:
        k.pop("released", None)
        if len(a) > 11: a = (*a[:11], None, *a[12:])
    return real(*a, **k)
_core.plan_local = plan_local
import numpy as np
from realtime.navigation import navigator as N
if "gaits" in other: N.Gaits.update = lambda self, tracks: [np.array(k.velocity, float) for k in tracks]
c = N.NavigatorConfig().local
for k, v in P.items(): assert getattr(c, k) == type(getattr(c, k))(v), k
from realtime.config import g1
for k, v in M.items(): assert getattr(g1.core_config().local_map, k) == type(getattr(g1.core_config().local_map, k))(v), k
if "starts" in other:
    from realtime.benchmarks import closed_loop_batch as B; B.RELEASED = 0.0
print("MUT", os.environ.get("MUT", ""), flush=True)
