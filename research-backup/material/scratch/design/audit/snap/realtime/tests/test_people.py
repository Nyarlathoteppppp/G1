"""Moving people: tracking in simulated scans of a robot that stands still, and what the local planner makes of them."""
import numpy as np
import pytest

from realtime import _core
from realtime.config import g1
from realtime.navigation.navigator import LocalNavigator, NavigatorConfig
from realtime.simulation.sensors import Mid360
from realtime.simulation.synthetic import _Track
from realtime.simulation.world import Walker, World


# ---- tracking ---------------------------------------------------------------------------------------
def watch(world: World, seconds: float, seed: int = 0):
    """Yields (time, local map, true positions, true velocities) while a robot stands at the origin."""
    T = np.eye(4)
    T[2, 3] = 0.75
    T = T @ np.asarray(g1.T_BODY_IMU)
    origin = (T @ np.asarray(g1.T_IMU_LIDAR))[:3, 3]
    still = _Track(-1.0, 100.0, np.repeat(T[None, :3, :3], 3, 0), np.repeat(T[None, :3, 3], 3, 0))
    lidar, local = Mid360(np.random.default_rng(seed)), _core.LocalMap(g1.core_config().local_map)
    scene, ids = world.scene()
    foot = np.zeros(3)
    local.assume_free(0.0, 0.0, 1.0, 0.0)
    for k in range(1, int(round(seconds / lidar.period))):
        t = k * lidar.period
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


@pytest.mark.parametrize("ahead,offset", [(2.4, 0.0), (2.6, 0.0), (2.6, 0.2), (2.6, -0.3)])
def test_steps_out_of_the_way_of_somebody_who_does_not(ahead, offset):
    """Somebody walks straight at the standing robot. Waiting is not an answer. (From less than 2 s away nothing helps.)"""
    r, gap = meet((ahead, offset), (-1.2, 0.0))
    assert r.feasible and abs(r.command[1]) > 0.1 and gap > 0.35


@pytest.mark.parametrize("creep", [-0.08, 0.08])
def test_dodges_to_the_side_where_it_is_faster(creep):
    """A robot that creeps to one side gets less far to the other, because the correction ends at the largest command."""
    r, gap = meet((2.0, 0.0), (-1.0, 0.0), creep)
    assert r.command[1] * creep > 0 and gap > 0.35


def test_random_starts_are_fair():
    from realtime.benchmarks.closed_loop_batch import SCENES, start_poses

    for scene in ("crossing", "ledge"):
        w = SCENES[scene]()
        for x, y, _ in start_poses(scene, 12, seed=1, cell=0.3):
            assert w.clearance(np.array([x, y, 0.0])) > 0.4 and abs(w.floor_height(x, y)) < 0.02
            assert all(np.linalg.norm(np.subtract((x, y), k.position())) > 1.0 for k in w.walkers)
