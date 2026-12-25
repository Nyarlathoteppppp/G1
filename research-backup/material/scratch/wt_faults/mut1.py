import pytest
from realtime.simulation import closed_loop
old = closed_loop.ClosedLoop.fault
closed_loop.ClosedLoop.fault = lambda self, *kinds: old(self, *[k for k in kinds if k != "plan_loss"])
import realtime.tests.test_faults as t
trip = t.drive(t.ON_THE_WAY, 20.0, predictor=t.OraclePredictor())
print("events", trip.sim.core.safety.events, trip.sim.timeline)
print("closed", [(round(g[0], 2), g[1], g[2], [round(float(x), 2) for x in g[3:]]) for g in trip.sim.gate if g[0] > 6.4 and (g[1] != "active" or not any(g[3:]))][::5])
tr = trip.sim.trace
print([(round(r[0], 1), round(float(r[1]), 2), round(float(r[2]), 2)) for r in tr[::100]])
