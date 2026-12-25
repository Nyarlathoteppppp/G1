import sys
sys.path.insert(0, "/home/user/G1")
import numpy as np
import pytest
from realtime import _core
from realtime.tests.conftest import *
from realtime.tests.test_search import *


def test_it(run, monkeypatch, capsys):
    k = Task(run)
    flood = _core.cost_to_go
    k.m.things.looked._set(np.zeros((0, 2)), np.zeros(0, np.int32), np.zeros(0))
    s0 = k.s._snapshot()
    k.m.grid.snapshot(include=[(60.0, 0.0)])
    s1 = k.s._snapshot()
    with capsys.disabled():
        print("grid", k.m.grid.state.shape, "before", s0[0].shape, "after", s1[0].shape, "known", (s1[0] > 0).mean(), "free", (s1[0] == 1).mean(), "unknown", (s1[0] == 0).mean())

        def counted(grid, *a):
            out = flood(grid, *a)
            print("flood", out.shape, "finite", np.isfinite(out).mean(), "allow", a[-1].allow_unknown if len(a) > 2 else "default")
            return out
        monkeypatch.setattr(_core, "cost_to_go", counted)
        print(k.go(1.0))
