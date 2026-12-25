"""Moving people: tracking in simulated scans of a robot that stands still, and what the local planner makes of them."""
from types import SimpleNamespace

import numpy as np
import pytest

from realtime import _core
from realtime.config import g1
from realtime.geometry import make, rot
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.simulation.sensors import Mid360
from realtime.simulation.synthetic import _Track
from realtime.simulation.world import Walker, World


# ---- tracking ---------------------------------------------------------------------------------------
def watch(world: World, seconds: float, seed: int = 0, velocity=(0.0, 0.0)):
    """Yields (time, local map, true positions, true velocities) while a robot stands at the origin, or glides away from there."""
    T = np.eye(4)
    T[2, 3] = 0.75
    T = T @ np.asarray(g1.T_BODY_IMU)
    start = T[:3, 3].copy()
    lidar, local = Mid360(np.random.default_rng(seed)), _core.LocalMap(g1.core_config().local_map)
    scene, ids = world.scene()
    local.assume_free(0.0, 0.0, 1.0, 0.0)
    for k in range(1, int(round(seconds / lidar.period))):
        t = k * lidar.period
        foot = np.array([*velocity, 0.0]) * t
        T[:3, 3] = start + foot
        origin = (T @ np.asarray(g1.T_IMU_LIDAR))[:3, 3]
        still = _Track(-1.0, 100.0, np.repeat(T[None, :3, :3], 3, 0), np.repeat(T[None, :3, 3], 3, 0))
        for i, w in zip(ids, world.walkers):
            w.advance(lidar.period, t, foot[:2])
            scene.move(i, (*w.position(), w.height / 2), np.eye(3, dtype=np.float32))
        scan = lidar.scan(scene, still, t)
        xyz = scan.xyz @ (T[:3, :3] @ np.asarray(g1.T_IMU_LIDAR)[:3, :3]).T + origin
        local.update(t, xyz.astype(np.float32), origin, foot)
        yield t, local, np.array([w.position() for w in world.walkers]), np.array([w.velocity(t) for w in world.walkers])


def hall(*walkers) -> World:
    w = World(name="hall").floor(-8, -8, 8, 8).wall(-6, -5, 6, -5).wall(-6, 5, 6, 5)
    w.walkers = list(walkers)
    return w


def nearest(local, p):
    seen = [k for k in local.tracks if k.hits >= 3]
    return min(seen, key=lambda k: np.linalg.norm(k.position - p), default=None)


def test_person_is_tracked_at_its_centre_and_not_at_its_visible_side():
    errors = []
    for t, local, p, v in watch(hall(Walker([(2.5, -3.5), (2.5, 3.5)], speed=1.0, start=1.0)), 6.0):
        if t > 2.5:
            k = nearest(local, p[0])
            assert k is not None and 0.12 < k.radius < 0.4
            errors.append([*(k.position - p[0]), *(k.velocity - v[0])])
    e = np.array(errors)
    assert np.abs(e[:, :2]).max() < 0.12 and np.abs(e[:, :2].mean(0)).max() < 0.05
    assert np.percentile(np.linalg.norm(e[:, 2:], axis=1), 90) < 0.2


def test_person_who_turns_round_is_not_carried_on():
    late = []
    for t, local, p, v in watch(hall(Walker([(2.5, -1.5), (2.5, 1.5)], speed=1.2, start=1.0, loop=True)), 7.0):
        k = nearest(local, p[0])
        turned = 1.0 + 2.5 * np.floor((t - 1.0) / 2.5)
        if t > 3.0 and t - turned > 0.7:
            late.append(np.linalg.norm(k.velocity - v[0]))
    assert np.percentile(late, 90) < 0.3


def test_person_behind_a_pillar_keeps_its_speed():
    w = hall(Walker([(3.0, -3.0), (3.0, 3.0)], speed=1.0, start=1.0))
    w.cylinder(2.0, 0.0, 0.0, 0.2, 2.5)
    seen = []
    for t, local, p, v in watch(w, 7.0):
        if t > 2.5 and abs(p[0][1]) > 0.75:                     # out of the shadow, also just after it
            k = nearest(local, p[0])
            seen.append(np.linalg.norm(k.velocity - v[0]) if k is not None and np.linalg.norm(k.position - p[0]) < 0.4 else np.inf)
    assert np.isfinite(seen).mean() > 0.9 and np.percentile(seen, 85) < 0.35


def test_somebody_at_the_edge_of_a_shadow_does_not_seem_to_swerve():
    """The robot glides along, and with it the shadow of a pillar. Nobody has ever looked at the place that comes out of it, so the half of the
    person that is there was not counted, and the other half drifts to one side. The planner then walks past on the wrong one."""
    w = hall(Walker([(1.6, 3.0), (1.6, -2.7)], speed=1.2, start=0.5, loop=True))
    w.cylinder(0.95, -1.6, 0.0, 0.25, 2.5)
    aside, turned = [], 0.5 + 5.7 / 1.2
    for t, local, p, v in watch(w, turned + 1.6, velocity=(0.1, 0.0)):
        if t > 1.5 and not 0 <= t - turned < 0.3:
            k = nearest(local, p[0])
            aside.append([k.position[0] - p[0][0], k.velocity[0]])
    assert np.abs(aside).max(0) == pytest.approx([0, 0], abs=0.15) and np.abs(aside).max(0)[0] < 0.08


def test_nobody_is_seen_in_a_static_room():
    w = hall()
    w.cylinder(2.0, 0.5, 0.0, 0.2, 2.5).box(1.0, -3.0, 0.0, 2.0, -2.0, 1.0)
    for t, local, *_ in watch(w, 5.0):
        assert not [k for k in local.tracks if k.hits >= 2 and np.linalg.norm(k.velocity) > 0.2]


def test_blind_edges_lie_beside_the_shadow_of_a_wall():
    w = World(name="corner").floor(-8, -8, 8, 8).box(1.4, 0.3, 0.0, 1.6, 3.5, 2.2)
    for _, local, *_ in watch(w, 3.0):
        pass
    e = np.asarray(local.blind_edges)
    assert len(e) and np.linalg.norm(e, axis=1).max() < 3.2
    assert (e[:, 0] > 1.3).all() and (e[:, 1] > -0.4).all()       # behind the wall, nowhere else in the open hall
    assert np.linalg.norm(e - [1.8, 0.45], axis=1).min() < 0.5


def test_the_shadow_of_somebody_who_walks_by_is_no_blind_corner():
    """The robot walks slowly past places that hide people. Behind somebody it sees anyway this would only keep it from getting away."""
    edges = [len(local.blind_edges) for t, local, *_ in watch(hall(Walker([(2.0, -3.5), (2.0, 3.5)], speed=1.0, start=1.0)), 6.0) if t > 2.5]
    assert np.mean(np.array(edges) > 0) < 0.05


def test_somebody_who_turns_round_is_known_to_walk_all_the_time():
    """For a moment the speed is nothing. Then he was neither in the list of the planner nor in the map."""
    gone = []
    for t, local, p, v in watch(hall(Walker([(2.5, -1.5), (2.5, 1.5)], speed=1.0, start=1.0, loop=True)), 10.5):
        if t > 2.0:
            gone.append(not any(k.walks and np.linalg.norm(k.position - p[0]) < 0.5 for k in local.tracks))
    assert not np.any(gone)


def test_somebody_who_stops_does_not_walk_any_more():
    for t, local, p, v in watch(hall(Walker([(2.5, -2.0), (2.5, 0.5)], speed=1.0, start=1.0)), 5.2):
        if 2.0 < t < 3.4:
            assert any(k.walks for k in local.tracks)
    assert not any(k.walks for k in local.tracks)


def obstacles(local) -> np.ndarray:
    iy, ix = np.nonzero(np.asarray(local.state) == 2)
    return np.column_stack([ix, iy]) * local.config.cell + np.asarray(local.grid_origin) + 0.5 * local.config.cell


@pytest.mark.parametrize("route, loop", [([(2.5, -3.5), (2.5, 3.5)], False), ([(4.5, 0.6), (1.2, 0.6)], True)])
def test_somebody_who_walks_leaves_no_obstacles_behind(route, loop):
    """The hall is open behind them: no ray comes back from there, so what they left would stay for good."""
    left = []
    for t, local, p, v in watch(hall(Walker(route, speed=1.0, start=1.0, loop=loop)), 7.5):
        q = obstacles(local)
        q = q[np.abs(q[:, 1]) < 4.5]
        if t > 2.2 and np.linalg.norm(v[0]) > 0:
            left.append((np.linalg.norm(q - p[0], axis=1) > 0.6).sum())
    assert np.mean(np.array(left) > 0) < 0.1 and max(left) < 12


@pytest.mark.parametrize("x", [1.3, 2.5])
def test_somebody_who_stops_is_an_obstacle(x):
    """First he is in the list of those who walk, then in the map, and always in one of the two."""
    for t, local, p, v in watch(hall(Walker([(x, -2.0), (x, 0.5)], speed=1.0, start=1.0)), 6.0):
        cells = (np.linalg.norm(obstacles(local) - p[0], axis=1) < 0.3).sum()
        if t > 3.0:
            assert cells > 5 or any(k.walks and np.linalg.norm(k.position - p[0]) < 0.2 for k in local.tracks)
        if t > 5.2:
            assert cells > 5 and not any(k.walks for k in local.tracks)


def test_things_beside_and_under_somebody_who_walks_stay():
    """A table is half a metre beside the way. Something low lies in the way, the robot might be too close by now to see it again."""
    w = hall(Walker([(2.2, -3.5), (2.2, 3.5)], speed=1.0, start=1.5))
    w.box(2.7, -0.6, 0.0, 3.2, 0.6, 0.8).box(2.05, 1.4, 0.0, 2.35, 1.7, 0.3)
    table, low = [], []
    for t, local, *_ in watch(w, 7.0):
        if t > 1.4:
            q = obstacles(local)
            table.append(((q[:, 0] > 2.65) & (q[:, 0] < 2.85) & (np.abs(q[:, 1]) < 0.65)).sum())
            low.append(((np.abs(q[:, 0] - 2.2) < 0.2) & (np.abs(q[:, 1] - 1.55) < 0.2)).sum())
    assert min(table) > 0.6 * table[0] > 5 and min(low) > 0.5 * low[0] > 3


# ---- planning ---------------------------------------------------------------------------------------
def test_speed_beside_a_hidden_place_leaves_time_to_stop():
    n = LocalNavigator(NavigatorConfig())
    c, last = n.cfg, 0.0
    for d in (0.8, 1.2, 1.6, 2.0, 2.5, 3.0):
        v = n._blind_limit(np.array([[d, 0.4]]), np.zeros(3))
        assert v >= last
        last = v
        if v > c.blind_min_speed + 1e-6:
            walked = c.blind_person_speed * (c.blind_reaction + v / c.local.decel)
            driven = v * c.blind_reaction + v ** 2 / (2 * c.local.decel)
            assert walked + driven <= np.hypot(d - 0.05, 0.4) - 0.65 + 1e-6
    assert n._blind_limit(np.array([[-0.5, 0.4]]), np.zeros(3)) == np.inf              # already passed
    assert n._blind_limit(np.zeros((0, 2)), np.zeros(3)) == np.inf


def meet(position, velocity, creep=0.0, radius=0.22, dt=0.12):
    """Command of a standing robot in an empty hall, and the distance between its centre and the person's hull on the way."""
    from realtime.tests.test_safety_and_planner import Room

    c = _core.LocalPlannerConfig()
    c.creep = np.array([0.0, creep, 0.0])
    person = _core.MovingDisc(np.array(position, float), np.array(velocity, float), radius, 0.1)
    r = Room(8.0).plan((0, 0, 0), (2.5, 0.0), moving=[person], config=c)
    p = np.asarray(r.trajectory)[:, :2]
    q = np.asarray(position) + dt * np.arange(1, len(p) + 1)[:, None] * np.asarray(velocity)
    return r, np.hypot(*(p - q).T).min() - radius


@pytest.mark.parametrize("ahead,offset", [(2.8, 0.0), (3.4, 0.0), (2.6, 0.2), (2.6, -0.3)])
def test_steps_out_of_the_way_of_somebody_who_does_not(ahead, offset):
    """Somebody walks straight at the standing robot. Waiting is not an answer. (From less than 2.2 s away nothing keeps the distance: the robot
    gets only 0.23 m/s to the side.)"""
    r, gap = meet((ahead, offset), (-1.2, 0.0))
    assert r.feasible and abs(r.command[1]) > 0.1 and gap > 0.35


@pytest.mark.parametrize("creep", [-0.08, 0.08])
def test_dodges_to_the_side_where_it_is_faster(creep):
    """A robot that creeps to one side gets less far to the other, because the correction ends at the largest command."""
    r, gap = meet((2.4, 0.0), (-1.0, 0.0), creep)
    assert r.command[1] * creep > 0 and gap > 0.35


@pytest.mark.parametrize("ahead", [1.2, 1.8])
def test_dodges_as_far_as_it_can_when_contact_cannot_be_avoided(ahead):
    """No command keeps the wanted distance any more. All of them being bad is no reason to stand still: people may still swerve."""
    r, _ = meet((ahead, 0.05), (-1.2, 0.0))
    assert r.feasible and r.command[1] < -0.2


@pytest.mark.parametrize("velocity, released", [((0.45, 0.0, 0.0), (0.0, 0.0, 0.0)), ((0.45, 0.0, 0.0), (0.5, 0.0, 0.0)), ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)), ((0.2, 0.2, 0.0), (0.2, 0.3, 0.0))])
def test_knows_what_the_safety_gate_makes_of_its_command(velocity, released):
    """The gate lets a command grow only slowly. After a moment of braking the robot gets slower for a while, whatever it is told now.
    A planner that looks only at the speed of the body believes that it still gets across in front of somebody."""
    from realtime.benchmarks.encounters import DT, Body
    from realtime.tests.test_safety_and_planner import Room, active, healthy

    r = Room(8.0).plan((0, 0, 0), (3.0, 0.0), velocity=velocity, released=np.array(released))
    gate, body, way = active(), Body((0.0, 0.0, 0.0), np.random.default_rng(0)), []
    gate._last, body.v[:] = np.array(released, float), velocity
    for n in range(1, 61):
        body.step(n * DT, gate.step(healthy(1.2 + n * DT, r.command, velocity=body.v)).command)
        way.append(body.q[:2].copy())
    assert r.command[0] > 0.45
    for s in (0.6, 1.2):
        assert np.linalg.norm(np.asarray(r.trajectory)[round(s / 0.12) - 1, :2] - way[round(s / DT) - 1]) < 0.05


def track(position, velocity, t, walks=True, sigma=0.17):
    return SimpleNamespace(id=1, position=np.array(position, float), velocity=np.array(velocity, float), radius=0.21, hits=20, t=t, walks=walks,
                           covariance=np.diag([0.004, 0.004, sigma ** 2, sigma ** 2]))


def meeting(person, start, goal, seconds, walking=0.5, noise=0.0, late=0.05, room=None, config=None, seed=0):
    """The robot walks from `start` to `goal`, and somebody whose position and velocity as the tracker tells them are `person(t, late)` does not
    care. Returns the smallest gap between the two, where the robot is in the end, and what the planner said ten times a second."""
    from realtime.benchmarks.encounters import DT, SENT, Body
    from realtime.runtime.messages import Goal, Guidance
    from realtime.safety.supervisor import SafetyConfig
    from realtime.tests.test_safety_and_planner import Room

    rng = np.random.default_rng(seed)
    nav, body, acc, goal = LocalNavigator(config or NavigatorConfig()), Body(start, np.random.default_rng(0)), SafetyConfig().acc_v * DT, Goal(1, np.array(goal, float))
    view, discs, sent, waiting, low, said = (room or Room(9.0)).view(), np.array([(d.x, d.y, d.r) for d in nav.cfg.local.footprint]), np.array([walking, 0.0, 0.0]), [], np.inf, []
    body.v[:] = aim = sent
    for n in range(int(seconds / DT)):
        t = n * DT
        if n % 5 == 0:
            p, v = person(t - late, True)
            view.tracks[:] = [track(p + rng.normal(0, noise, 2), v + rng.normal(0, 2 * noise, 2), t - late)]
            q = body.ahead(t, 0.08)
            nav.accept(Guidance(t, np.eye(4), goal, np.array([body.q[:2], goal.position])))
            said.append(nav.step(t, view, make(rot("z", q[2]), [*q[:2], 0.0]), body.velocity(t), 0.13, None, sent).command)
            waiting.append((t + SENT, said[-1]))
        if waiting and waiting[0][0] <= t:
            aim = waiting.pop(0)[1]
        sent = np.where(np.abs(aim) > np.abs(sent), sent + np.clip(aim - sent, -acc, acc), aim)
        body.step(t, sent)
        hull = body.q[:2] + discs[:, :2] @ rot("z", body.q[2])[:2, :2].T
        low = min(low, float((np.linalg.norm(hull - person(t + DT, False)[0], axis=1) - discs[:, 2]).min()) - 0.22)
    return low, body.q, np.array(said)


def cross(before, distance, speed, room=None, seconds=None, turn=np.inf):
    """The robot walks towards a line on which somebody comes, `before` metres ahead of it. The person is `distance` away from where
    the ways cross, and begins to turn round `turn` metres behind it. Returns the smallest gap between the two and where the robot is
    in the end."""
    from realtime.benchmarks.encounters import TURN, turned

    back = (distance + turn) / speed

    def person(t, seen):
        """The velocity of the tracker is some tenths of a second old."""
        y = speed * (min(t, back) + turned(t - back)[0]) - distance
        return np.array([0.0, y]), np.array([0.0, speed * turned(t - back - (0.15 if seen else 0.0))[1]])
    return meeting(person, (-before, 0.0, 0.0), (4.0, 0.0), seconds or (distance + (1.5 if np.isinf(turn) else 2 * turn + 0.5)) / speed + TURN, room=room)[:2]


@pytest.mark.parametrize("before, distance, speed", [(0.7, 1.4, 0.8), (0.7, 1.8, 0.8), (0.9, 3.0, 1.2), (0.7, 2.2, 1.2), (0.7, 2.6, 1.2)])
def test_does_not_enter_the_way_of_somebody_when_it_cannot_leave_it_again(before, distance, speed):
    """All of these can be avoided with 5 cm to spare by some manoeuvre of two commands. A robot that goes on because the contact is not
    certain yet finds out in the middle of the other's way."""
    assert cross(before, distance, speed)[0] > 0.05


@pytest.mark.parametrize("before, distance, speed", [(0.7, 4.4, 1.2), (0.9, 3.6, 0.8), (0.3, 2.2, 1.2), (0.0, 1.8, 1.2)])
def test_goes_on_when_there_is_time(before, distance, speed):
    """The robot is across, or about to be, when the other one gets there."""
    low, q = cross(before, distance, speed)
    assert low > 0.1 and q[0] > 0.6


def test_remembers_how_somebody_walked_who_slows_down():
    from realtime.navigation.navigator import Gaits

    gaits, seen = Gaits(), []
    for t in np.arange(0.0, 6.0, 0.1):                                    # stops within half a second, stands, and comes back after 5 s
        v = np.interp(t, [1.0, 1.5, 5.0, 5.4], [1.0, 0.0, 0.0, -1.0])
        seen.append(gaits.update([track((0.0, 0.0), (0.0, v), t), SimpleNamespace(id=2, velocity=np.array([0.5, 0.0]), t=t)]))
    y = np.array([g[0][1] for g in seen])
    assert min(y[:22]) >= 0.8 and max(np.abs(y[30:50])) < 0.01 and y[-1] == -1.0
    assert all(g[1] == pytest.approx([0.5, 0.0]) for g in seen)
    assert not gaits.update([])


# Found by an independent review just before the work was paused on 2026-12-25 and confirmed, not repaired yet: `Gaits` lets the remembered walk follow
# the speed down when it falls by less than a fifth from one position to the next. See NEXT_STEPS.md, item 1. Remove the marks with the repair.
known_defect = pytest.mark.xfail(strict=True, reason="Gaits forgets the walk of somebody who slows down little by little, NEXT_STEPS.md item 1")


@pytest.mark.parametrize("seconds", [0.6, 1.0, pytest.param(1.5, marks=known_defect), pytest.param(2.0, marks=known_defect)])
def test_remembers_the_walk_of_somebody_who_slows_down_little_by_little(seconds):
    """Positions come ten times a second, and from one to the next nobody loses a fifth of his speed. Until he comes back it must be known
    how fast he walked, because that tells how far his turn has got."""
    from realtime.navigation.navigator import Gaits

    gaits = Gaits()
    for t in np.arange(0.0, 1.0 + seconds, 0.1):
        v = 1.0 - 2.0 * max(t - 1.0, 0.0) / seconds                       # begins to turn after one second
        g = gaits.update([track((0.0, 0.0), (0.0, v), t)])[0][1]
        assert g == pytest.approx(v) if abs(v) >= 0.95 else g > 0.95 or g == pytest.approx(v) and abs(v) >= 0.75, (t, v, g)


class Turner(Walker):
    """Walks along his route and turns round on the spot at `turn_at`, which takes him `turn` seconds."""
    turn_at, turn = 4.0, 2.0

    def _way(self, now):
        from realtime.benchmarks.encounters import turned

        return turned((now - self.turn_at) / self.turn)

    def advance(self, dt, now, robot):
        self.s = self.speed * (max(min(now, self.turn_at) - self.start, 0.0) + self.turn * self._way(now)[0])

    def velocity(self, now):
        return super().velocity(now) * self._way(now)[1]


@known_defect
@pytest.mark.parametrize("turn", [1.0, 2.0])
def test_knows_how_somebody_walked_when_he_turns_round(turn):
    """The same with the tracker, which smooths the speed."""
    from realtime.navigation.navigator import Gaits

    who, gaits, known = Turner([(1.6, -3.5), (1.6, 3.5)], speed=1.0, start=1.0), Gaits(), []
    who.turn = turn
    for t, local, p, v in watch(hall(who), who.turn_at + turn):
        k = [(k, g[1]) for k, g in zip(local.tracks, gaits.update(local.tracks)) if k.walks and np.linalg.norm(k.position - p[0]) < 0.5]
        if t > who.turn_at and k and abs(k[0][0].velocity[1]) < 0.5:
            known.append(k[0][1])
    assert len(known) >= 4 and min(known) > 0.85, known


def test_does_not_overlook_somebody_who_is_just_turning_round():
    """He is right in front of the robot, and the tracker says that he stands. The map does not show him yet."""
    from realtime.runtime.messages import Goal, Guidance
    from realtime.tests.test_safety_and_planner import Room

    speed = []
    for turning in (False, True):
        nav, view, goal = LocalNavigator(NavigatorConfig()), Room(9.0).view(), Goal(1, np.array([4.0, 0.0]))
        view.tracks[:] = [track((1.3, 0.0), (0.0, 0.05), 0.0, walks=turning, sigma=0.45)]
        nav.accept(Guidance(0.0, np.eye(4), goal, np.array([[0.0, 0.0], goal.position])))
        speed.append(nav.step(0.1, view, np.eye(4), np.array([0.3, 0.0, 0.0]), 0.13, None, np.array([0.3, 0.0, 0.0])).command[0])
    assert speed[0] > 0.45 and speed[1] < 0.2


@pytest.mark.parametrize("distance, speed, turn", [(1.1, 0.8, 1.1), (1.1, 1.0, 1.2), (1.4, 0.8, 1.0), (1.4, 1.0, 1.2), (1.4, 1.2, 1.5)])
def test_does_not_step_behind_somebody_who_may_come_back(distance, speed, turn):
    """He walks past in front of the robot, and `turn` metres further on he begins to turn round. Whoever is in the middle of his way then does
    not get out of it any more: it takes the robot about three seconds to cross."""
    assert cross(0.8, distance, speed, turn=turn)[0] > 0.05


def test_somebody_who_slows_down_may_be_turning_round():
    """He passed in front of the robot at 0.9 m/s, and now, at the same place and with the same velocity as somebody who has always been slow,
    he hardly moves any more. If this is a turn, he is back when the robot is in the middle of his way."""
    from realtime.tests.test_safety_and_planner import Room

    def ahead(gait):
        person = _core.MovingDisc(np.array([1.0, 1.3]), np.array([0.0, 0.1]), 0.22, 0.1, np.array(gait))
        return Room(8.0).plan((0, 0, 0), (3.0, 0.0), velocity=(0.4, 0.0, 0.0), released=np.array([0.4, 0.0, 0.0]), moving=[person]).command[0]
    assert ahead((0.0, 0.1)) > 0.4 and ahead((0.0, 0.9)) < 0.2


def test_goes_on_behind_somebody_who_has_left():
    """There is no point in waiting until he is out of sight."""
    low, q = cross(0.8, 0.9, 1.0, seconds=6.5)
    assert q[0] > 0.5


@pytest.mark.parametrize("seed", range(4))
@pytest.mark.parametrize("speed", [0.8, 1.2])
def test_makes_up_its_mind(speed, seed):
    """Somebody walks straight towards the robot. One side is as good as the other, and with every new measurement another one looks better.
    The legs need a second to follow, so a robot that changes its mind gets nowhere. To start, step aside and come back takes a change of the
    command by 3 to 5 m/s altogether."""
    low, q, said = meeting(lambda t, seen: (np.array([5.5 - speed * t, 0.0]), np.array([-speed, 0.0])), (0.0, 0.0, 0.0), (6.0, 0.0), 6.5 / speed, walking=0.0, noise=0.025, seed=seed)
    assert low > 0.15 and np.linalg.norm(np.diff(said, axis=0) * [1, 1, 0.3], axis=1).sum() < 7


def test_random_starts_are_fair():
    from realtime.benchmarks.closed_loop_batch import SCENES, start_poses

    for scene in ("crossing", "ledge"):
        w = SCENES[scene]()
        for x, y, _ in start_poses(scene, 12, seed=1, cell=0.3):
            assert w.clearance(np.array([x, y, 0.0])) > 0.4 and abs(w.floor_height(x, y)) < 0.02
            assert all(np.linalg.norm(np.subtract((x, y), k.position())) > 1.0 for k in w.walkers)


def test_nobody_walks_into_a_robot_that_may_not_move_yet():
    """The robot is released after about six seconds. Whoever comes along before that would hit it whatever the planner does. Starts that
    are merely uncomfortable stay."""
    from realtime.benchmarks.closed_loop_batch import SCENES, start_poses

    w, near = SCENES["crossing"](), []
    starts = np.array(start_poses("crossing", 80, cell=0.3))[:, :2]
    for k in range(64):
        for m in w.walkers:
            m.advance(0.1, 0.1 * k, np.array([99.0, 99.0]))
        near.append([np.linalg.norm(starts - m.position(), axis=1) for m in w.walkers])
    assert np.min(near) > 0.75
    assert np.abs(starts[:, 0] - 4.0).min() < 0.5              # the way of the first one, further on
