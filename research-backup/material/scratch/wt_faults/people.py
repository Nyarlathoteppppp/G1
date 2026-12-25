import numpy as np
import realtime.tests.test_runtime as t
from realtime.mapping.consistency import ConsistencyCheck
from realtime.mapping.backend import MapBackend, BackendConfig
old = ConsistencyCheck.__call__
def spy(self, T, cl, g):
    k = old(self, T, cl, g); print("   ", T[:2, 3].round(2).tolist(), "common", round(k.common, 1), "new", round(k.new, 2), "missing", round(k.missing, 2), "ok", k.ok); return k
ConsistencyCheck.__call__ = spy
o = MapBackend.relocalize
def r(self, *a, **k):
    for doubt in (0,):
        self.cfg.reloc_doubt = doubt
        x = o(self, *a, **k); print("doubt", doubt, "ok", x.ok, x.T_map_imu[:2, 3].round(2), round(x.inlier_ratio, 3), round(x.runner_up, 3))
    return x
MapBackend.relocalize = r
try:
    t.test_people_next_to_the_robot_do_not_make_the_wrong_place_certain()
    print("passed")
except AssertionError as e:
    print("failed", str(e)[:200])
