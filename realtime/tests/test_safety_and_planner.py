"""Safety gate and local planner on hand-made geometry. No simulation, no recorded data."""
from types import SimpleNamespace

import numpy as np
import pytest

from realtime import _core
from realtime.mapping.global_grid import GlobalGrid
from realtime.navigation.navigator import DriftObserver, LocalNavigator, NavigatorConfig
from realtime.runtime.messages import Goal, Guidance, LocalView
from realtime.safety.supervisor import SafetyConfig, SafetyInput, SafetySupervisor, State


# ---- helpers ----------------------------------------------------------------------------------------
def wall(p, q, n=400, z=1.0):
    u = np.linspace(0, 1, n)[:, None]
    return np.column_stack([np.array(p) + (np.array(q, float) - np.array(p)) * u, np.full(n, z)])


def turned(points, degrees):
    a = np.radians(degrees)
    return points @ np.array([[np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0], [0, 0, 1]])


def healthy(now, command=(0.0, 0.0, 0.0), **changes):
    return SafetyInput(**{**dict(now=now, lidar_age=0.05, imu_age=0.005, command=np.array(command, float), command_age=0.05), **changes})


def active(**config):
    s = SafetySupervisor(SafetyConfig(**config))
    for k in range(60):
        s.step(healthy(0.02 * k))
    assert s.arm(1.2) and s.step(healthy(1.2)).state is State.ACTIVE
    return s


def settle(s, now=1.2, steps=100, **inputs):
    for k in range(steps):
        out = s.step(healthy(now + 0.02 * (k + 1), **inputs))
    return out


# ---- protective field -------------------------------------------------------------------------------
def test_field_ahead_and_beside():
    s = SafetySupervisor()
    front = wall((1, -1), (1, 1))
    assert s.free_distance(front, np.array([0.3, 0, 0])) == pytest.approx(0.61, abs=0.01)
    assert np.isinf(s.free_distance(front, np.array([-0.15, 0, 0]))) and np.isinf(s.free_distance(front, np.array([0, 0.15, 0])))
    right = wall((-2, -0.27), (2, -0.27))
    assert np.isinf(s.free_distance(right, np.array([0.3, 0, 0])))            # passing a wall that is already close
    assert np.isinf(s.free_distance(right, np.array([0.3, 0.1, 0])))          # leaving it
    assert s.free_distance(right, np.array([0.3, -0.1, 0])) < 0.1             # approaching it
    assert s.free_distance(right, np.array([0, -0.15, 0])) < 0.05


def test_field_needs_alignment_in_a_gap():
    s = SafetySupervisor()
    gap = np.vstack([wall((-2, -0.36), (2, -0.36)), wall((-2, 0.36), (2, 0.36))])
    free = [s.free_distance(turned(gap, d), np.array([0.3, 0, 0])) for d in (0, 3, 6, 15)]
    assert np.isinf(free[0]) and free[1] > free[2] > free[3] and free[3] < 0.12


def test_field_ignores_low_high_and_single_points():
    s, v = SafetySupervisor(), np.array([0.3, 0, 0])
    assert np.isinf(s.free_distance(wall((1, -1), (1, 1), z=0.05), v)) and np.isinf(s.free_distance(wall((1, -1), (1, 1), z=1.8), v))
    assert np.isinf(s.free_distance(np.array([[0.8, 0.0, 1.0]] * 3), v))


def test_blocked_command_keeps_the_part_that_leads_away():
    s = active()
    out = settle(s, command=(0.4, 0.15, 0.0), points_body=wall((0.45, -1), (0.45, 1)))
    assert out.command[0] == 0 and out.command[1] == pytest.approx(0.15) and "protective_slow" in out.reasons
    out = settle(s, now=3.3, command=(0.4, 0.0, 0.0), points_body=wall((0.45, -1), (0.45, 1)))
    assert not out.command[:2].any() and "protective_stop" in out.reasons


@pytest.mark.parametrize("distance", [0.6, 0.8, 1.2, 2.0])
def test_passed_speed_can_stop_in_time(distance):
    s = active()
    out = settle(s, command=(0.6, 0, 0), points_body=wall((distance, -1), (distance, 1)), points_age=0.1)
    v, c = out.command[0], s.cfg
    assert v * (0.1 + c.reaction) + v * v / (2 * c.decel) <= max(0.0, distance - c.front - c.margin) + 1e-6


def test_turning_does_not_swing_the_hands_into_a_wall():
    s = active()
    side = wall((0.3, 0.30), (0.5, 0.30))
    assert "turn_blocked" in settle(s, command=(0, 0, 0.6), points_body=side).reasons
    assert settle(s, now=3.3, command=(0, 0, -0.6), points_body=side).command[2] == pytest.approx(-0.6)


# ---- states ---------------------------------------------------------------------------------------------
def test_never_moves_before_it_is_armed():
    s = SafetySupervisor()
    for k in range(100):
        out = s.step(healthy(0.02 * k, command=(0.5, 0, 0)))
        assert out.state in (State.INIT, State.READY)
    assert out.state is State.READY


@pytest.mark.parametrize("fault, reason", [({"lidar_age": 0.5}, "lidar_timeout"), ({"imu_age": 0.2}, "imu_timeout"), ({"controller_ready": False}, "controller_not_walking"),
                                           ({"lidar_age": float("nan")}, "lidar_timeout"), ({"robot_state_age": 0.3}, "robot_state_lost"), ({"motion_conflict": True}, "motion_conflict")])
def test_transient_faults_hold_and_recover(fault, reason):
    s = active()
    out = settle(s, steps=5, command=(0.4, 0, 0), **fault)
    assert out.state is State.HOLD and not out.command.any() and reason in out.reasons
    assert settle(s, now=1.4, steps=10, command=(0.4, 0, 0)).state is State.HOLD      # not at once
    assert settle(s, now=1.7, steps=60, command=(0.4, 0, 0)).state is State.ACTIVE


@pytest.mark.parametrize("fault, reason", [({"estop": True}, "estop"), ({"remote_active": True}, "manual_takeover"), ({"tilt": 0.6}, "tilt"), ({"robot_state_age": 2.0}, "robot_state_lost")])
def test_latched_faults_need_an_operator(fault, reason):
    s = active()
    assert settle(s, steps=2, command=(0.4, 0, 0), **fault).state is State.LATCHED
    out = settle(s, now=1.3, steps=100, command=(0.4, 0, 0))
    assert out.state is State.LATCHED and reason in out.reasons and not out.command.any()
    assert s.arm(3.4) and s.step(healthy(3.42)).state is State.ACTIVE


def test_lost_localisation_latches_after_a_second():
    s = active()
    assert settle(s, steps=20, position_sigma=2.0).state is State.HOLD
    assert settle(s, now=1.7, steps=60, position_sigma=2.0).state is State.LATCHED


def test_stale_or_invalid_command_is_zero():
    s = active()
    assert not settle(s, command=(0.4, 0, 0), command_age=0.5).command.any()
    assert not settle(s, now=3.3, command=(np.nan, 0, 0)).command.any()


def sway(t):
    """Body velocity of a robot that marches on the spot: forward, sideways, turning. As large as in the simulation of the G1."""
    a = 2 * np.pi * 1.8 * t
    return np.array([0.05 * np.sin(2 * a), 0.12 * np.sin(a), 0.2 * np.cos(a)])


def among_people(t):
    """Commands of a planner that changes its mind all the time: short dashes in changing directions, turns, pauses."""
    k = int(t / 0.7)
    way = np.random.default_rng(k).uniform(-0.9, 0.9)
    return np.array([[0.45 * np.cos(way), 0.45 * np.sin(way), 0.0], [0.15, 0.1, 0.4], [0.3, -0.2, -0.3], [0.0, 0.0, 0.0]][k % 4])


@pytest.mark.parametrize("asked, within", [(lambda t: np.array([0.5, 0, 0]), 2.5), (lambda t: np.array([0, 0, 0.5]), 3.0), (among_people, 7.0)], ids=["ahead", "turn", "among_people"])
def test_a_robot_that_does_not_follow_is_disarmed(asked, within):
    """It marches on the spot, whatever it is told."""
    s, now = active(), 1.2
    while s.state is State.ACTIVE and now < 12.0:
        now += 0.02
        s.step(healthy(now, command=asked(now), velocity=sway(now)))
    assert s.state is State.LATCHED and s.latched == {"not_following_commands"} and now < 1.2 + within
    # In shadow mode the commands never reach the robot, so it cannot be blamed for standing still.
    assert settle(active(), steps=300, command=(0.5, 0, 0), executed=False).state is State.ACTIVE


@pytest.mark.parametrize("asked", [lambda t: np.array([0.5 * (t % 3 < 1.2), 0, 0]), among_people], ids=["stop_and_go", "among_people"])
def test_a_robot_that_follows_late_and_slowly_is_not_blamed(asked):
    """It answers after 0.3 s, takes as long to speed up, reaches half of the speed, and sways."""
    s, now, late, v = active(), 1.2, [np.zeros(3)] * 15, np.zeros(3)
    while now < 120.0:
        now += 0.02
        late.append(s.step(healthy(now, command=asked(now), velocity=v + sway(now))).command)
        v = v + (0.5 * late.pop(0) - v) * 0.02 / 0.3
        assert s.state is State.ACTIVE, now


@pytest.mark.parametrize("latch, why", [("start_latched", "adapter_restarted"), ("takeover_latched", "manual_takeover"), ("estop_latched", "estop")])
def test_an_adapter_that_waits_for_the_operator_disarms(latch, why):
    """After its start and after a takeover the adapter passes nothing on until it has seen this gate closed. Without that the robot
    would stand there, released by one side only, and nobody would know why."""
    s = active()
    out = settle(s, steps=2, command=(0.4, 0, 0), executed=False, refusal=("supervisor_not_active", latch))
    assert out.state is State.LATCHED and out.reasons == (why,)
    # The latch falls once this gate is closed. The next release by the operator is good for both.
    assert settle(s, now=1.3, steps=100, refusal=("supervisor_not_active",)).state is State.LATCHED
    assert s.arm(3.4) and s.step(healthy(3.42)).state is State.ACTIVE
    # Before anybody has armed the robot it is nobody's business.
    s = SafetySupervisor()
    for k in range(60):
        s.step(healthy(0.02 * k, refusal=(latch,)))
    assert s.arm(1.2)


@pytest.mark.parametrize("why", ["remote_offline", "rpc_failing"])
def test_an_adapter_that_does_not_pass_the_commands_on_disarms(why):
    """A short refusal ends by itself, a long one needs an operator. The robot need not have been told to walk in the meantime."""
    s = active()
    assert settle(s, steps=50, refusal=(why,)).state is State.ACTIVE
    assert settle(s, now=2.2, steps=50).state is State.ACTIVE and settle(s, now=3.2, steps=60, refusal=(why,)).state is State.ACTIVE
    out = settle(s, now=4.4, steps=20, refusal=(why,))
    assert out.state is State.LATCHED and out.reasons == ("commands_refused",)


# ---- local planner --------------------------------------------------------------------------------------
class Room:
    """Occupancy drawn by hand, 5 cm cells, with the distance field and the cost-to-go of the real planner."""

    def __init__(self, size=6.0, cell=0.05):
        n = int(size / cell)
        self.cell, self.origin, self.state = cell, np.array([-size / 2, -size / 2]), np.ones((n, n), np.uint8)

    def box(self, x0, y0, x1, y1, value=2):
        i0, j0 = np.floor((np.array([x0, y0]) - self.origin) / self.cell + 1e-6).astype(int)
        i1, j1 = np.ceil((np.array([x1, y1]) - self.origin) / self.cell - 1e-6).astype(int)
        self.state[max(j0, 0):j1, max(i0, 0):i1] = value
        return self

    def esdf(self):
        from scipy.ndimage import distance_transform_edt

        return (distance_transform_edt(self.state < 2) * self.cell).astype(np.float32)

    def view(self):
        return LocalView(0.0, self.state, np.zeros(self.state.shape, np.float32), self.esdf(), self.origin, SimpleNamespace(cell=self.cell, moving_speed=0.35), [])

    def plan(self, pose, goal, velocity=(0, 0, 0), **k):
        g = _core.Grid(self.state, self.esdf(), self.cell, self.origin)
        f = _core.cost_to_go(g, np.array([goal], float), np.zeros(1, np.float32), _core.GridPlannerConfig())
        return _core.plan_local(g, np.array(pose, float), np.array(velocity, float), f, **k)


def test_ways_end_at_a_narrow_gap_and_at_the_unknown():
    """Next to a wall is no way, but a robot that stands there needs one out. This help must not reach through the wall."""
    room = Room().box(1.0, -9, 1.1, -0.15).box(1.0, 0.15, 1.1, 9)         # 0.3 m wide
    room.state[:, :10] = 0
    c = _core.GridPlannerConfig()
    c.allow_unknown = False
    f = _core.cost_to_go(_core.Grid(room.state, room.esdf(), room.cell, room.origin), np.array([[-1.0, 0.0]]), np.zeros(1, np.float32), c)
    at = lambda x, y: f[tuple(np.floor((np.array([y, x]) - room.origin[::-1]) / room.cell).astype(int))]
    assert np.isfinite([at(0.0, 0.0), at(0.72, 1.0), at(0.92, 1.0), at(0.97, -1.0)]).all()
    assert np.isinf([at(1.6, 0.0), at(2.0, 1.0), at(2.5, -2.0)]).all()
    assert np.isinf(f[:, :10]).all()


def test_heading_is_not_taken_through_a_wall():
    """The goal lies right behind the wall, the way leads around its end. The robot must not turn towards the wall."""
    room = Room().box(-3, 0.35, 1.0, 0.45)
    r = room.plan((-0.8, 0.0, 0.0), (-0.8, 1.5))
    assert r.feasible and r.command[0] > 0.2 and r.command[2] < 0.12


def test_robot_that_faces_a_wall_can_leave():
    room = Room().box(0.45, -3, 0.55, 3)
    r = room.plan((0, 0, 0), (0, 2.5))
    assert r.feasible and (abs(r.command[2]) > 0.2 or abs(r.command[1]) > 0.05) and r.command[0] < 0.13


@pytest.mark.parametrize("speed", [0.0, 0.3, 0.5])
def test_chosen_command_leaves_room_to_stop(speed):
    room = Room().box(1.0, -3, 1.2, 3)
    c = _core.LocalPlannerConfig()
    for age in (0.1, 0.5):
        r = room.plan((0, 0, 0), (2.5, 0), (speed, 0, 0), age=age, config=c)
        v = float(np.hypot(*r.command[:2]))
        assert not v or r.time_to_collision >= min(c.horizon, age + c.stop_reaction + v / (2 * c.decel)) - 1e-6


def test_narrow_gap_is_passed_slowly():
    open_room, gap = Room(), Room().box(-3, 0.36, 3, 0.5).box(-3, -0.5, 3, -0.36)
    fast, slow = (r.plan((-1, 0, 0), (2.5, 0), (0.3, 0, 0)).command[0] for r in (open_room, gap))
    assert fast > 0.5 and 0.1 < slow < 0.45


@pytest.mark.parametrize("pose", [(0.22, -0.21, 2.56), (-0.7, -0.33, 1.57)])
def test_stepping_away_from_a_table_leads_away(pose):
    """The hands are at the corner or at the edge. A turn into the table must not be cheaper than a step back only because
    it is over at once."""
    r = Room().box(-1.4, 0, 0, 0.8).plan(pose, (-2.5, -0.4), config=LocalNavigator(NavigatorConfig())._away)
    assert r.command[0] < -0.1 and r.time_to_collision > 2.0


def test_unknown_ground_is_not_entered():
    room = Room().box(0.8, -3, 3, 3, value=0)
    r = room.plan((0, 0, 0), (2.5, 0), (0.4, 0, 0))
    assert not r.command[0] or r.time_to_collision > 0.8


def test_waits_for_somebody_who_crosses():
    room = Room()
    crossing = [_core.MovingDisc(np.array([1.2, -1.2]), np.array([0.0, 1.0]), 0.25, 0.1)]
    r = room.plan((0, 0, 0), (2.5, 0), (0.5, 0, 0), moving=crossing)
    p = np.asarray(r.trajectory)
    t = 0.12 * np.arange(1, len(p) + 1)
    gap = np.hypot(p[:, 0] - 1.2, p[:, 1] - (-1.2 + t)) - 0.25
    assert gap.min() > 0.25


def walk(room, start, goal_yaw, seconds, route=None, pace=1.0):
    """A robot that does what the local navigator says, on the way to a goal in the middle of the room, or along a route.
    `pace`: which part of the command becomes a motion."""
    nav, q, v, goal = LocalNavigator(NavigatorConfig()), np.array(start, float), np.zeros(3), Goal(1, np.zeros(2) if route is None else np.array(route[-1], float), goal_yaw)
    view = room.view()
    for k in range(int(10 * seconds)):
        R = np.array([[np.cos(q[2]), -np.sin(q[2])], [np.sin(q[2]), np.cos(q[2])]])
        T = np.eye(4)
        T[:2, :2], T[:2, 3] = R, q[:2]
        nav.accept(Guidance(0.1 * k, np.eye(4), goal, np.array([q[:2], [0.0, 0.0]] if route is None else route, float)))
        out = nav.step(0.1 * k, view, T, v, 0.15)
        v = v + (pace * out.command - v) * np.array([0.25, 0.25, 0.5])
        q += 0.1 * np.array([*(R @ v[:2]), v[2]])
    return out.mode.value, q


@pytest.mark.parametrize("x,y", [(0.5, 0.2), (0.55, 0.2), (0.55, 0.25)])
@pytest.mark.parametrize("start", [-1.0, 0.4])
def test_last_turn_is_finished_when_there_is_room(x, y, start):
    """The way to look at something may lead between two posts. The robot likes to keep away from them, but it has 0.16 m
    or more on every side and is only at the goal when it faces the right way."""
    mode, q = walk(Room().box(x, y, x + 0.1, y + 0.1).box(x, -y - 0.1, x + 0.1, -y), (0, 0, start), 0.0, 5.0)
    assert mode == "arrived" and abs(q[2]) < 0.21


@pytest.mark.parametrize("start", [(-0.42, 0.0, -1.5), (-0.55, 0.0, -0.9), (0.0, 0.45, 0.0), (0.45, 0.1, 0.0), (-1.2, 0.0, 0.0)])
def test_goal_is_reached_before_the_last_turn(start):
    """A robot that turns too early has to walk the rest sideways, which it does not like either."""
    mode, q = walk(Room(), start, -1.5, 9.0)
    assert mode == "arrived" and np.hypot(*q[:2]) < 0.32 and abs(q[2] + 1.5) < 0.21


@pytest.mark.parametrize("pace,mode", [(0.0, "recovery"), (0.2, "goto")])
def test_a_last_turn_that_does_not_take_place_is_noticed(pace, mode):
    """In a narrow place the planner may go on asking for a turn that the safety gate stops. A slow turn is left alone."""
    assert walk(Room(), (0, 0, 0), 1.5, 7.0, pace=pace)[0] == mode


@pytest.mark.parametrize("trouble, used", [("held by the safety gate", 0.5), ("no news from the mapping process", 5.5)])
def test_a_robot_that_may_not_move_is_not_stuck(trouble, used):
    """The way is free all the time. Only the time in which the robot could have used it counts as a lack of progress. Without news
    it goes on along the last route for another 5 s."""
    nav, view, T, modes = LocalNavigator(NavigatorConfig()), Room().view(), np.eye(4), []
    T[0, 3] = -2.0
    for t in np.arange(0.0, 80.0, 0.1):
        now = trouble if 0.5 < t < 70.5 else ""
        if not now.startswith("no news"):
            nav.accept(Guidance(t, np.eye(4), Goal(1, np.zeros(2)), np.array([[-2.0, 0.0], [0.0, 0.0]])))
        modes.append(nav.step(t, view, T, np.zeros(3), 0.15, free=not now.startswith("held")).mode.value)
    assert "recovery" not in modes[:706] and modes[707] == "goto"
    assert modes.index("recovery") == pytest.approx(10 * (70.5 + 6.0 - used), abs=2)


def test_a_robot_that_is_held_now_and_then_still_notices_that_it_is_stuck():
    """The time in which it is held does not count, but it does not make up for the time before either."""
    nav, view, T, log = LocalNavigator(NavigatorConfig()), Room().view(), np.eye(4), []
    T[0, 3] = -2.0
    for t in np.arange(0.0, 30.0, 0.1):
        nav.accept(Guidance(t, np.eye(4), Goal(1, np.zeros(2)), np.array([[-2.0, 0.0], [0.0, 0.0]])))
        free = t % 3.0 > 0.55                    # 0.6 s of every 3 s
        log.append((nav.step(t, view, T, np.zeros(3), 0.15, free=free).mode.value, free))
    begin = next(k for k, (mode, _) in enumerate(log) if mode == "recovery")
    assert 6.0 <= 0.1 * sum(free for _, free in log[:begin]) < 6.5
    # A turn that has begun is finished as well, not begun anew after every pause.
    end = next(k for k in range(begin, len(log)) if log[k][0] != "recovery")
    assert 2.2 < 0.1 * sum(free for _, free in log[begin:end]) < 2.6


def person(t, x, y, vx):
    return SimpleNamespace(id=1, position=np.array([x, y]), velocity=np.array([vx, 0.0]), radius=0.3, hits=9, t=t, covariance=0.01 * np.eye(4), walks=True)


@pytest.mark.parametrize("who, turning, first", [(None, False, 6.0), ((-2.0, 1.8), False, 26.0), (None, True, 6.0), ((0.0, 1.0), True, 26.0), ((0.0, 1.8), True, 6.0)],
                         ids=["alone", "people", "last turn", "last turn, people", "last turn, people elsewhere"])
def test_people_nearby_excuse_a_robot_that_does_not_get_on_for_a_while(who, turning, first):
    """Somebody who walks about may be in the way and will go away. But a robot that has not come closer for so long is stuck, whoever
    walks past it. A turn on the spot is only hindered by those who are close."""
    nav, view, T, modes = LocalNavigator(NavigatorConfig()), Room().view(), np.eye(4), []
    if not turning:
        T[0, 3] = -2.0
    for t in np.arange(0.0, 40.0, 0.1):
        side = 1 if t % 4 < 2 else -1                     # to and fro, slowly enough to stay in the picture
        view.tracks[:] = [] if who is None else [person(t, who[0] + 0.05 * side, who[1], 0.4 * side)]
        nav.accept(Guidance(t, np.eye(4), Goal(1, np.zeros(2), 1.5 if turning else None), np.array([T[:2, 3], [0.0, 0.0]])))
        modes.append(nav.step(t, view, T, np.zeros(3), 0.15).mode.value)
    assert modes.index("recovery") == pytest.approx(10 * first, abs=3)


def test_a_robot_waits_between_its_attempts():
    """Something is in the way that the route does not know yet. The next route may lead around it, and what stands there may go."""
    nav, view, T, modes = LocalNavigator(NavigatorConfig()), Room().box(0.5, -3, 0.6, 3).view(), np.eye(4), []
    T[0, 3] = -2.0
    for t in np.arange(0.0, 60.0, 0.1):
        nav.accept(Guidance(t, np.eye(4), Goal(1, np.array([2.0, 0.0])), np.array([[-2.0, 0.0], [2.0, 0.0]])))
        modes.append(nav.step(t, view, T, np.zeros(3), 0.15).mode.value)
    begins = [k for k in range(1, len(modes)) if modes[k] == "recovery" != modes[k - 1]]
    assert len(begins) == 6 and begins[0] >= 20 and min(np.diff(begins)) >= 40
    assert "failed" not in modes[:260] and modes[-1] == "failed"


def test_what_has_changed_is_known_as_soon_as_it_is_in_sight():
    """Two doors 5.5 m away, one of them open at the last visit, now it is the other one. The planner has to know at once that a way is
    closed. That a way is open is only believed from close by: from afar a thin thing is easily missed."""
    def seen(*doors):
        room = Room(12.8)
        for y in doors:
            room.box(5.5, y - 0.4, 5.6, y + 0.4)
        return SimpleNamespace(state=room.state, ground=np.zeros(room.state.shape, np.float32), grid_origin=room.origin, config=SimpleNamespace(cell=0.05))
    grid = GlobalGrid()
    grid.add(grid.make_patch(0, seen(1.0), np.eye(4)), np.eye(4))
    state, _, origin = grid.snapshot(grid.make_patch(-1, seen(-1.0), np.eye(4), compress=False), np.eye(4))
    at = lambda s, x, y: s[tuple(np.floor((np.array([y, x]) - origin[::-1]) / 0.05).astype(int))]
    assert at(state, 5.52, 1.0) == at(state, 5.52, -1.0) == 2 and at(state, 5.0, 0.0) == 1
    assert at(grid.state, 5.52, -1.0) == 1                         # somebody may just stand there; it is not remembered from so far away


def test_drift_is_learned_and_removed():
    d, drift = DriftObserver(), np.array([0.01, -0.03, 0.02])
    command, v = np.array([0.0, 0.0, 0.3]), np.zeros(3)
    for k in range(300):
        released = d.correct(command)
        v += (released + drift - v) * 0.25
        d.update(0.1 * k, released, v)
    np.testing.assert_allclose(v, command, atol=0.005)
    assert not d.correct(np.zeros(3)).any()                    # a robot that shall stand gets exactly zero


def test_commands_that_nobody_carries_out_teach_no_drift():
    """Before the robot is armed the gate already shows what it would release, and in shadow mode somebody else moves the robot."""
    for free in (False, True):
        nav, view, T, last = LocalNavigator(NavigatorConfig()), Room().view(), np.eye(4), np.zeros(3)
        T[0, 3] = -2.0
        for t in np.arange(0.0, 5.0, 0.1):
            nav.accept(Guidance(t, np.eye(4), Goal(1, np.zeros(2)), np.array([[-2.0, 0.0], [0.0, 0.0]])))
            last = nav.step(t, view, T, np.zeros(3), 0.15, released=last, free=free).command
        assert last[0] > 0.2 and bool(nav.drift.bias.any()) is free


def test_speed_limits_of_the_first_steps_only_go_down():
    from realtime.config import g1
    c, d = g1.limit_speed(g1.core_config(), 0.2, 0.4), g1.limit_speed(g1.core_config(), 5.0, 5.0)
    ref = g1.core_config()
    assert (c.navigator.max_speed, c.navigator.max_yaw_rate, c.navigator.local.max_vy) == pytest.approx((0.2, 0.4, 0.2))
    assert (c.safety.max_vx, c.safety.max_vy, c.safety.max_wz, c.safety.degraded_speed) == (0.2, 0.2, 0.4, 0.2)
    assert (d.navigator.max_speed, d.safety.max_vx, d.safety.max_wz) == (ref.navigator.max_speed, ref.safety.max_vx, ref.safety.max_wz)
    for bad in ((0.1, None), (None, 0.0)):
        with pytest.raises(ValueError):
            g1.limit_speed(g1.core_config(), *bad)


@pytest.mark.parametrize("yaw", [0.4, 1.2])
def test_no_short_cut_through_ground_that_only_the_route_knows(yaw):
    """The route leads around a wall behind which the goal is. The local map has not seen the wall yet, only that nothing is
    known there: the way to the goal is still the route."""
    mode, q = walk(Room().box(-3, 0.5, 3, 3, value=0), (0, 0, yaw), None, 5.0, route=[(0, 0), (2.2, 0), (2.2, 1.6), (0, 2)])
    assert mode == "goto" and q[0] > 1.0 and q[1] < 0.5
