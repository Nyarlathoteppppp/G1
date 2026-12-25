"""How long an outage may be before an operator is needed. Nobody arms again here."""
import numpy as np
from realtime.simulation.closed_loop import ClosedLoop, Fault, RunConfig
from realtime.simulation.world import SCENES
for kinds, ds in (("imu_loss", (0.8, 1.0, 1.2, 1.6, 1.9)), ("lidar_loss", (1.4, 1.8, 2.0, 2.4)), ("lidar_loss+imu_loss", (0.8, 1.2, 1.8)), ("lidar_loss+imu_loss+state_loss+command_loss", (0.4, 0.8, 0.95, 1.2))):
    for d in ds:
        w = SCENES["office"](); w.start = (8.15, -0.35, -1.682)
        sim = ClosedLoop(w, RunConfig(0, 10 + d + 3.0, faults=tuple(Fault(k, 10.0, d) for k in kinds.split("+"))))
        r = sim.run()
        ev = [(round(t - 10, 2), e) for t, e in sim.core.safety.events if t >= 10]
        print(f"{kinds} {d}: {'latched' if sim.core.last_safety.state.value == 'latched' else sim.core.last_safety.state.value} new odometry {sim.core.lat.events('odometry_restarted')} map error {r['map_error_cm']} {ev}", flush=True)
