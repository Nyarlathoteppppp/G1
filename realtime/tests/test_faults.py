"""Every kind of fault has the effect that it promises, and the robot does what ARCHITECTURE.md says about it. Simulation only.

Two short runs of the closed loop with one fault after the other. What the long ones lead to is in `benchmarks/fault_matrix.py`."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime.benchmarks.fault_matrix import CASES
from realtime.g1_adapter.motion import MotionGate
from realtime.runtime.contract import RobotState
from realtime.safety.supervisor import State
from realtime.semantic_memory.depth import ViewConfig
from realtime.simulation.closed_loop import FAULTS, ClosedLoop, Fault, RunConfig
from realtime.simulation.detector import DetectorConfig, SimDetector
from realtime.simulation.world import World
from realtime.vision.lingbot_local import OraclePredictor

ON_THE_WAY = {"plan_loss": (7.5, 0.8), "state_loss": (9.5, 0.5), "model_loss": (11.0, 1.5), "lost_map": (13.0, 2.0), "lidar_thin": (15.5, 0.5, 0.5),
              "legs_stuck": (16.2, 0.4), "map_restart": (17.0, 1.0, 2.0), "control_restart": (19.0, 0.5)}
WITH_A_CAMERA = {"camera_clock": (6.5, 1.6, 5.0), "camera_loss": (9.5, 1.0)}


def room() -> World:
    w = World(name="room", goal=(11.0, 0.0, None))
    w.floor(-2, -2.5, 13, 2.5).wall(-2, -2.5, 13, -2.5).wall(-2, 2.5, 13, 2.5).wall(-2, -2.5, -2, 2.5).wall(13, -2.5, 13, 2.5)
    return w.box(3, 1.6, 0, 4, 2.4, 1.1, label="crate").cylinder(8, -1.9, 0, 0.3, 1.5)


class Trip:
    """What happened, by the clock of the simulation."""

    def __init__(self, sim: ClosedLoop, faults: dict):
        self.sim, self.faults, self.rows, self.scans, self.feet, self.images, self.fused = sim, faults, [], [], [], [], []
        front, guard = sim.core.front, sim.core.guard
        self._spy(front, "on_scan", lambda scan: self.scans.append((sim.robot.t, len(scan.xyz))))
        self._spy(sim.core, "on_feet", lambda t, feet, *a: self.feet.append((t, np.array(feet))))
        self._spy(sim.core, "offer_image", lambda k, cam, image, t, **kw: self.images.append((sim.robot.t, t)))

        def watch(now, **kw):
            f, m = sim.core.front, sim.core.map
            goal, answer, colored = f.nav.goal, f.prediction, m._last_color.get(0)
            self.rows.append((now, None if f.guidance is None else f.guidance.t, m.scan_count, m.frame, id(m), goal and goal.id, answer and answer.t_obs))
            if colored is not None and (not self.fused or self.fused[-1][1] != colored):
                self.fused.append((now, colored))
            return guard(now, **kw)
        sim.core.guard = watch

    @staticmethod
    def _spy(owner, name, note):
        old = getattr(owner, name)

        def call(*a, **kw):
            note(*a, **kw)
            return old(*a, **kw)
        setattr(owner, name, call)

    def during(self, kind: str, rows, after: float = 0.0, more: float = 0.0) -> list:
        """The rows from `after` seconds past the beginning of the fault to `more` seconds past its end."""
        t0, d = self.faults[kind][:2]
        return [r for r in rows if t0 + after < r[0] < t0 + d + more]

    def moving(self, t: float) -> bool:
        """Whether the command that the robot follows at this time is not zero."""
        return any(next(e for e in reversed(self.sim.executed) if e[0] <= t)[1:])


def drive(faults: dict, seconds: float, **parts) -> Trip:
    sim = ClosedLoop(room(), RunConfig(0, seconds, faults=[Fault(k, *v) for k, v in faults.items()], **parts.pop("run", {})), **parts)
    trip = Trip(sim, faults)
    sim.run()
    return trip


@pytest.fixture(scope="module")
def trip():
    return drive(ON_THE_WAY, 20.0, predictor=OraclePredictor())


def test_no_plan(trip):
    """The command becomes stale and the robot stops, the gate stays open, and it walks on with the next plan."""
    gate = trip.during("plan_loss", trip.sim.gate, 0.45)
    assert gate and all(g[1] == "active" and "command_stale" in g[2] and not any(g[3:]) for g in gate)
    t0, d = ON_THE_WAY["plan_loss"]
    assert trip.moving(t0) and not trip.moving(t0 + 0.6) and trip.moving(t0 + d + 0.5)


def test_no_state_of_the_robot(trip):
    gate = trip.during("state_loss", trip.sim.gate, 0.25)
    assert gate and all(g[1] == "hold" and g[2] == ("robot_state_lost",) for g in gate)
    t0, d = ON_THE_WAY["state_loss"]
    assert trip.moving(t0) and not trip.moving(t0 + 0.4) and trip.moving(t0 + d + 1.0)
    assert not any("latched" in what for t, what in trip.sim.core.safety.events if t < 19)


def test_no_answers_of_the_model(trip):
    """The robot walks on without them."""
    assert len({r[6] for r in trip.during("model_loss", trip.rows)}) == 1 < len({r[6] for r in trip.rows if r[0] < 11})
    assert all(g[1] == "active" and any(g[3:]) for g in trip.during("model_loss", trip.sim.gate, more=1.0))


def test_mapping_process_hangs(trip):
    """The robot follows the route it has. Afterwards the scans that have been waiting are entered into the map."""
    rows = trip.during("lost_map", trip.rows, 0.02)
    assert len({r[1:4] for r in rows}) == 1 and rows[-1][0] - rows[-1][1] > 1.8
    later = trip.during("lost_map", trip.rows, 2.0, 0.3)[-1]
    assert later[2] - rows[-1][2] >= 18 and later[0] - later[1] < 0.5
    assert all(g[1] == "active" and any(g[3:]) for g in trip.during("lost_map", trip.sim.gate, more=1.0))


def test_mapping_process_starts_anew(trip):
    """It goes on with the last autosave, in the same frame and with the same goal, and the robot does not notice."""
    before, after = trip.during("map_restart", trip.rows, -0.1)[0], trip.during("map_restart", trip.rows, 1.0, 1.0)[-1]
    assert before[4] != after[4] and before[3] == after[3] and before[5] == after[5]
    assert 0 < after[2] < 20 and after[0] - after[1] < 0.5 and len(trip.sim.core.map.color) > 10000
    assert all(g[1] == "active" and any(g[3:]) for g in trip.during("map_restart", trip.sim.gate, more=1.0))


def test_control_process_starts_anew(trip):
    """The robot stops by itself. The new odometry is another one, and nobody but the operator can release the motion again."""
    t0, d = ON_THE_WAY["control_restart"]
    assert trip.moving(t0) and not trip.moving(t0 + 0.5) and not trip.during("control_restart", trip.sim.gate, 0.02)
    assert trip.sim.core.front.session == pytest.approx(t0, abs=0.01) and trip.sim.gate[-1][1] in ("init", "ready")
    assert "control half started anew" in [what for _, what in trip.sim.core.safety.events] and not trip.moving(20.0)
    assert not trip.moving(t0 + 0.38)                    # the adapter has noticed it before the last command has run out


@pytest.mark.parametrize("operator", [False, True])
def test_adapter_starts_anew(operator):
    """With the adapter all sensors are gone, and nothing reaches the robot any more, no order to stop either: it stops by itself. The
    new adapter hands over scans once it knows their clock, and lets no command pass until the operator has armed the robot again."""
    t0, d = 7.5, 0.8
    trip = drive({"adapter_restart": (t0, d)}, 12.0, run=dict(rearm=operator))
    assert trip.moving(t0 + 0.35) and not trip.moving(t0 + 0.5) and trip.during("adapter_restart", trip.sim.gate, 0.15)[0][1] == "hold"
    assert not [t for t, _ in trip.scans if t0 + 0.1 < t < t0 + d + 1.0] and trip.during("adapter_restart", trip.scans, d + 1.0, 1.3)
    assert not trip.during("adapter_restart", trip.feet, 0.01) and trip.during("adapter_restart", trip.feet, d, 0.1)
    # The safety gate would open again by itself. It learns that the adapter waits for the operator, and says so.
    [when] = [t for t, what in trip.sim.core.safety.events if what == "latched adapter_restarted"]
    assert t0 + d <= when < t0 + d + 0.1 and trip.moving(11.9) == operator
    # The latch of the adapter does not depend on the one of the control half.
    trip.sim.core.safety.state = State.ACTIVE
    gate = trip.sim.adapter = MotionGate(trip.sim.adapter.permit)
    assert not gate.evaluate(1.0, np.zeros(3), {"t": 1.0, "state": "active"}, RobotState(1.0, 500, remote_t=1.0)).live


def test_poor_data(trip):
    """Half of the points are missing, the joint angles do not change any more: neither stops the robot at once."""
    thin = np.mean([n for _, n in trip.during("lidar_thin", trip.scans, 0.05, 0.05)])
    assert thin == pytest.approx(0.5 * np.mean([n for t, n in trip.scans if t < 15]), rel=0.1)
    stuck = np.array([f for _, f in trip.during("legs_stuck", trip.feet, 0.01)])
    assert len(stuck) > 20 and np.ptp(stuck, axis=0).max() < 1e-9 < np.ptp([f for t, f in trip.feet if 8 < t < 9], axis=0).max()
    for kind in ("lidar_thin", "legs_stuck"):
        assert all(g[1] == "active" and any(g[3:]) for g in trip.during(kind, trip.sim.gate))


def test_images_with_a_wrong_stamp_or_none():
    """The map is not coloured with them, and goes on with the next good one."""
    look = drive(WITH_A_CAMERA, 11.2, run=dict(camera="forward", camera_size=(160, 120)))
    early = [stamp - now > 4.8 for now, stamp in look.during("camera_clock", look.images)]
    assert sum(early) == 4 and len(early) > 6 and not any(early[-3:])        # the fifth one shows that the clock has been changed
    arrival = {stamp: now for now, stamp in look.images}
    assert all(abs(arrival[stamp] - stamp - 0.045) < 0.05 for _, stamp in look.fused)
    assert not look.during("camera_clock", look.fused, 0.2, -0.8) and look.during("camera_clock", look.fused, 0.8)
    assert not look.during("camera_loss", look.images, 0.1) and not look.during("camera_loss", look.fused, 0.2) and look.during("camera_loss", look.fused, 1.0, 0.6)
    # The detector looks at the same pictures.
    sim, eyes = look.sim, SimDetector(DetectorConfig(miss=0.0), 0, ViewConfig(patch=16))
    eyes.attach(sim)
    image, t = np.full((eyes.view.height, eyes.view.width, 3), 90, np.uint8), sim.robot.t
    for lost in (True, False):
        sim.run_cfg.faults = [Fault("detector_loss", 0.0, 100.0)] if lost else []
        assert eyes.submit(image, t, ["crate"]) is not lost
    eyes._due = 0.0
    sim.run_cfg.faults = [Fault("detector_loss", 0.0, 100.0)]
    assert eyes.poll() is None and not eyes.busy


def test_the_load_of_the_machine_does_not_change_the_run():
    """The search for a known place is repeated less often when it takes long. In the simulation it takes no time."""
    m = ClosedLoop(room(), RunConfig()).core.map
    m.backend = SimpleNamespace(recent_cloud=lambda: (np.zeros((9, 3)), np.eye(4)), T_map_odom=np.eye(4))
    m.stored = [SimpleNamespace(look=lambda *a: time.sleep(0.4))]
    m.packet = SimpleNamespace(trusted=True)
    m._recognise(5.0)
    assert m._next_search == 6.0


def test_every_kind_of_fault_has_a_case_in_the_benchmark():
    assert {k for c in CASES for k in c.parts or (c.kind,)} == {"none", *FAULTS}


def test_a_fault_that_cannot_act_is_refused():
    with pytest.raises(ValueError):
        Fault("lidar_los", 1.0)
    for kind in ("camera_loss", "camera_clock", "depth_loss", "model_loss", "detector_loss"):
        assert kind in FAULTS
        with pytest.raises(ValueError):
            ClosedLoop(room(), RunConfig(faults=[Fault(kind, 1.0)]))
