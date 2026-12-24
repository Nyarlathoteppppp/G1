"""Depth camera for the place in front of the feet, which the LiDAR in the head cannot see. Drawn and simulated depth, no recordings."""
import numpy as np
import pytest

from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, make, rot
from realtime.mapping.near_field import NearConfig, NearField
from realtime.runtime.front import FrontEnd
from realtime.simulation.sensors import Mid360, SimDepth
from realtime.simulation.synthetic import _Track, walk
from realtime.simulation.world import World

K = np.array([[425.0, 0, 423.5], [0, 425.0, 239.5], [0, 0, 1]])
V, U = np.mgrid[0:480, 0:848]
RAYS = np.stack([(U - K[0, 2]) / K[0, 0], (V - K[1, 2]) / K[1, 1], np.ones(U.shape)], -1)
UP = np.array([0.0, -np.cos(0.83), -np.sin(0.83)])      # of a lens that looks down by 47.6 degrees
LENS = 1.2                                              # its height [m]


def floor_depth():
    down = -(RAYS @ UP)
    return np.where(down > 0.05, LENS / np.maximum(down, 0.05), 0.0)


def as_image(z):
    return np.round(np.clip(z, 0, 60) * 1000).astype(np.uint16)


def reduce(z, **kw):
    return _core.depth_points(as_image(z), K, **{**dict(scale=0.001, block=8, min_range=0.28, max_range=2.0), **kw})


# ---- from the picture to a few reliable points ---------------------------------------------------------
def test_points_lie_exactly_where_they_were_measured():
    p = reduce(floor_depth())
    assert p.dtype == np.float32 and len(p) > 2500 and p[:, 2].min() > 0.28 and p[:, 2].max() < 2.0
    assert np.abs(p @ UP + LENS).max() < 0.002           # 1 mm steps of the picture; the slope inside a block adds nothing


def test_smeared_edges_give_no_points_in_the_air():
    """Stereo matching draws a ramp of false depths between a thing and what is behind it."""
    z = floor_depth()
    ramp = lambda x, a, b: np.interp(x, [a - 4, a, b, b + 4], [0, 1, 1, 0])
    face = ramp(U, 300, 420) * ramp(V, 180, 260)
    p = reduce(z * (1 - face) + 0.8 * face)
    height, on_face = p @ UP + LENS, np.abs(p[:, 2] - 0.8) < 0.01
    assert on_face.sum() > 100
    assert np.abs(height[~on_face]).max() < 0.02


def test_holes_and_specks_give_no_points():
    z = np.zeros(U.shape)
    assert len(reduce(z)) == 0
    z[100:102, 200:203] = 0.7                            # six pixels
    assert len(reduce(z)) == 0
    z = floor_depth()
    z[(U + V) % 2 == 0] = 0                              # half of the pixels are missing
    assert len(reduce(z)) > 2500


def test_a_small_thing_in_front_wins_over_what_is_behind_it():
    z = floor_depth()
    z[244:260, 404:420] = 0.9                            # 3.4 cm wide; covers one block and half of four others
    assert (np.abs(reduce(z)[:, 2] - 0.9) < 0.005).sum() == 5
    assert (np.abs(reduce(z, max_range=0.85)[:, 2] - 0.9) < 0.005).sum() == 0


# ---- local map with two sensors --------------------------------------------------------------------------
UNKNOWN, FREE, OBSTACLE, DROP = range(4)


def stand():
    """Pose of the LiDAR IMU of a robot that stands at the origin and looks along x."""
    T = np.eye(4)
    T[2, 3] = 0.75
    return T @ np.asarray(g1.T_BODY_IMU)


def look(world, seconds=1.2, depth=True, seed=0):
    """The local map of a robot that has just been switched on in `world`. The ground around its feet is assumed at first."""
    T, foot = stand(), np.zeros(3)
    still = _Track(-1.0, 100.0, np.repeat(T[None, :3, :3], 3, 0), np.repeat(T[None, :3, 3], 3, 0))
    lidar, camera = Mid360(np.random.default_rng(seed)), SimDepth(g1.depth_camera(), np.random.default_rng(seed + 1))
    to_world = lambda p: (p @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
    local, scene = _core.LocalMap(g1.core_config().local_map), world.scene()[0]
    local.assume_free(0.0, 0.0, 1.0, 0.0)
    origin = to_world(np.asarray(g1.T_IMU_LIDAR)[:3, 3])
    for t in np.arange(1, round(seconds / 0.1) + 1) * 0.1:
        scan = lidar.scan(scene, still, t)
        xyz = to_world(scan.xyz @ np.asarray(g1.T_IMU_LIDAR)[:3, :3].T + np.asarray(g1.T_IMU_LIDAR)[:3, 3])
        if depth:
            points, lens = camera.capture(scene, still, t - 0.03)
            local.update(t, xyz, origin, foot, to_world(points), to_world(lens))
        else:
            local.update(t, xyz, origin, foot)
    return local


def at(layer, local, x, y):
    i, j = np.floor((np.array([x, y]) - local.grid_origin) / local.config.cell).astype(int)
    return layer[j, i]


def hall():
    return World(name="hall").floor(-8, -8, 8, 8).wall(-6, -5, 6, -5).wall(-6, 5, 6, 5)


def test_low_box_below_the_view_of_the_lidar():
    w = hall().box(0.55, -0.2, 0.0, 0.75, 0.2, 0.12)
    blind, both = look(w, depth=False), look(w)
    assert at(blind.state, blind, 0.65, 0.0) == FREE             # what it is about: the LiDAR alone walks into it
    assert at(both.state, both, 0.65, 0.0) == OBSTACLE
    assert at(both.state, both, 0.65, 0.4) == FREE and at(both.state, both, 0.45, 0.0) == FREE


def test_edge_in_front_of_the_feet_ends_the_assumed_ground():
    w = World(name="edge").floor(-8, -8, 0.6, 8).box(0.6, -8, -0.5, 8, 8, -0.4)
    blind, both = look(w, depth=False), look(w)
    assert at(blind.state, blind, 0.7, 0.0) == at(blind.state, blind, 0.85, 0.0) == FREE
    assert at(both.state, both, 0.65, 0.0) == DROP               # hidden behind the edge, but rays pass below where the ground should be
    assert at(both.state, both, 0.7, 0.0) != FREE and at(both.state, both, 0.85, 0.0) != FREE
    assert at(both.state, both, 0.5, 0.0) == FREE


FLOOR = np.stack(np.meshgrid(np.arange(0.5, 1.6, 0.02), np.arange(-0.5, 0.5, 0.02), [0.0]), -1).reshape(-1, 3)
FAR = FLOOR + [-4.0, 0, 0]                                       # behind the robot: a scan that says nothing about the front
POST = np.stack(np.meshgrid([0.9], [0.0], np.arange(0.01, 0.6, 0.02)), -1).reshape(-1, 3)


class Hand:
    """Drawn returns instead of simulated sensors."""

    def __init__(self):
        self.local, self.t = _core.LocalMap(g1.core_config().local_map), 0.0
        self.local.assume_free(0.0, 0.0, 0.6, 0.0)

    def step(self, lidar, near=None, times=1):
        for _ in range(times):
            self.t += 0.1
            extra = () if near is None else (near.astype(np.float32), np.array([0.06, 0.0, 1.22]))
            self.local.update(self.t, lidar.astype(np.float32), np.array([0.0, 0.0, 1.22]), np.zeros(3), *extra)
        return self

    def state(self, x, y):
        return at(self.local.state, self.local, x, y)


def test_only_the_sensor_that_saw_a_thing_may_deny_it():
    """Stereo does not see a thin post, so its rays to the floor behind it prove nothing about what the LiDAR has seen."""
    h = Hand().step(np.vstack([FLOOR, POST[:20]]), times=5)          # low enough for rays through every part of it
    assert h.state(0.9, 0.0) == OBSTACLE
    assert h.step(FAR, FLOOR, times=20).state(0.9, 0.0) == OBSTACLE
    h = Hand().step(FLOOR, times=5).step(FAR, np.vstack([FLOOR, POST[:20]]), times=5)
    assert h.state(0.9, 0.0) == OBSTACLE
    assert h.step(FAR, FLOOR, times=6).state(0.9, 0.0) == FREE


def test_one_bad_picture_is_no_obstacle():
    speck = POST[:6] + [0, 0, 0.1]
    h = Hand().step(FLOOR, FLOOR, times=3)
    assert h.step(FAR, np.vstack([FLOOR, speck])).state(0.9, 0.0) == FREE
    assert h.step(FAR, FLOOR, times=3).state(0.9, 0.0) == FREE
    assert h.step(FAR, np.vstack([FLOOR, speck]), times=2).state(0.9, 0.0) == OBSTACLE


def test_lidar_keeps_the_say_about_the_ground():
    here, there = FLOOR[FLOOR[:, 1] < 0], FLOOR[FLOOR[:, 1] > 0.05]
    h = Hand().step(here, FLOOR + [0, 0, 0.04], times=5)
    g = h.local.ground
    assert abs(at(g, h.local, 1.0, -0.2)) < 1e-3 and at(g, h.local, 1.0, 0.3) == pytest.approx(0.04, abs=1e-3)
    assert h.state(1.0, 0.3) == FREE
    h.step(there, FLOOR + [0, 0, 0.04], times=2)                 # as soon as the LiDAR sees that part too, its height counts
    assert abs(at(h.local.ground, h.local, 1.0, 0.3)) < 1e-3


def test_offset_to_the_ground_of_the_lidar():
    h = Hand().step(FLOOR, times=5)
    lens = np.array([0.06, 0.0, 1.22])
    tilted = FLOOR.copy()
    tilted[:, 2] = 0.02 + 0.03 * (FLOOR[:, 0] - lens[0]) - 0.02 * FLOOR[:, 1]
    rng = np.random.default_rng(0)
    odd = tilted[rng.choice(len(tilted), 300, replace=False)] + [0, 0, 0.05]      # the top of something low
    pairs, offset, slope_x, slope_y, rms = h.local.near_offset(np.vstack([tilted, odd]).astype(np.float32), lens)
    assert pairs > 2000 and rms < 0.02
    assert offset == pytest.approx(0.02, abs=0.002) and slope_x == pytest.approx(0.03, abs=0.002) and slope_y == pytest.approx(-0.02, abs=0.002)
    h = Hand().step(FAR, FLOOR, times=5)                         # its own ground must not confirm the camera
    assert h.local.near_offset(tilted.astype(np.float32), lens)[0] == 0


def test_phantoms_where_the_lidar_looks_through_are_ignored():
    """Stereo matching invents things on glossy floors and repeated patterns. The LiDAR decides wherever it looks."""
    wall = np.stack(np.meshgrid([3.0], np.arange(-0.6, 0.6, 0.02), np.arange(-0.9, 1.6, 0.02)), -1).reshape(-1, 3)
    phantom = POST[:12] + [0.6, 0, 0.35]
    h = Hand().step(np.vstack([FLOOR, wall]), FLOOR, times=5)
    for _ in range(15):
        near = np.vstack([FLOOR, phantom])
        h.step(np.vstack([FLOOR, wall]), near)
        assert h.state(1.5, 0.0) == FREE
        assert not np.isin(np.arange(len(FLOOR), len(near)), h.local.near_index).any()       # nor may they stop the robot
    assert len(h.local.near_index) > 0.9 * len(FLOOR)
    h.step(FLOOR, np.vstack([FLOOR, phantom]), times=2)
    assert h.state(1.5, 0.0) == FREE                             # evidence of the LiDAR outlasts a scan without rays there
    h.step(FAR, np.vstack([FLOOR, phantom]), times=6)            # but not for long
    assert h.state(1.5, 0.0) == OBSTACLE
    assert h.step(np.vstack([FLOOR, wall])).state(1.5, 0.0) == FREE      # and one look through it is enough


def test_somebody_who_walks_past_the_feet_leaves_no_wall():
    """The LiDAR sees the body and the wall behind it, the camera only the legs, which are too low for the LiDAR."""
    a = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    tube = lambda r, z: np.array([[0.9 + r * np.cos(b), r * np.sin(b), h] for b in a for h in z])
    body, legs = tube(0.2, np.arange(0.65, 1.3, 0.05)), tube(0.12, np.arange(0.06, 0.4, 0.02))
    wall = np.stack(np.meshgrid([3.0], np.arange(-2, 2, 0.02), np.arange(-0.8, 1.6, 0.03)), -1).reshape(-1, 3)
    h = Hand().step(FLOOR, FLOOR, times=3)
    for y in np.arange(-1.6, 0.85, 0.1):                         # 1 m/s
        here = np.array([0.0, y, 0.0])
        h.step(np.vstack([wall[abs(0.3 * wall[:, 1] - y) > 0.25], body + here]), legs + here)
        if y > 0.05:                                             # known as a walking person by now
            assert max(k.velocity[1] for k in h.local.tracks) > 0.7
            assert h.state(0.9, y - 0.4) == FREE, y


# ---- the control half with a depth camera ------------------------------------------------------------------
NOMINAL = g1.depth_camera()


@pytest.fixture(scope="module")
def stroll():
    """A second of standing before a low box once the vertical is known, then four metres of walking."""
    w = World(name="room").floor(-4, -3, 9, 3).wall(-4, -3, 9, -3).wall(-4, 3, 9, 3).wall(-4, -3, -4, 3).wall(9, -3, 9, 3)
    return walk(w.box(0.5, 0.05, 0.0, 0.66, 0.35, 0.12), 10.0, speed=0.6, stand=3.0, seed=5)


def off(roll=0.0, pitch=0.0, lift=0.0):
    """True pose of a lens that is not mounted as assumed, turned about its own place. Angles in degrees."""
    T = np.asarray(NOMINAL.T_imu_cam)
    down = make(np.asarray(g1.T_BODY_IMU)[:3, :3])           # axes of the body in place of those of the IMU
    turn = down.T @ make(rot("x", np.radians(roll)) @ rot("y", np.radians(pitch)), [0, 0, lift]) @ down
    c = make(np.eye(3), T[:3, 3])
    return c @ turn @ inv(c) @ T


def follow(walked, mounted=None, delay=0.04, until=99.0, camera=True):
    """`delay`: from the picture to the end of the scan with which it is used."""
    front, k = FrontEnd(g1.core_config(), session=1.0), 0
    lens = SimDepth(NOMINAL, np.random.default_rng(2), mounted)
    for scan in walked.scans:
        if scan.t_end > until:
            break
        j = np.searchsorted(walked.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(walked.imu[k:j])
        k = j
        if camera:
            front.on_depth(scan.t_end - delay, *lens.capture(walked.scene, walked.track, scan.t_end - delay))
        front.on_scan(scan)
    return front


def heights(front, mounted):
    """Error of the corrected floor in front of a standing robot [m]."""
    x, y = np.meshgrid(np.arange(0.5, 1.5, 0.1), np.arange(-0.4, 0.5, 0.1))
    body = np.asarray(g1.T_BODY_IMU)
    floor = (np.column_stack([x.ravel(), y.ravel(), np.full(x.size, -0.75)]) - body[:3, 3]) @ body[:3, :3]
    C = np.asarray(NOMINAL.T_imu_cam) @ inv(mounted)
    seen = floor @ C[:3, :3].T + C[:3, 3]                    # what the software makes of it with the assumed mounting
    return ((front.near.correct(seen.astype(np.float32)) - floor) @ body[:3, :3].T)[:, 2]


def test_mounting_is_corrected_with_the_floor_that_both_see(stroll):
    crooked = off(1.5, -1.2, 0.02)
    alone, both = follow(stroll, camera=False), follow(stroll, crooked)
    assert np.abs(heights(follow(stroll, crooked, until=0.0), crooked)).max() > 0.03          # what there is to correct
    assert both.near.state == "aligned" and np.abs(heights(both, crooked)).max() < 0.008
    a, b = np.asarray(alone.local.state) == OBSTACLE, np.asarray(both.local.state) == OBSTACLE
    grown = np.pad(a, 3)
    grown = np.any([np.roll(grown, (i, j), (0, 1)) for i in range(-3, 4) for j in range(-3, 4)], 0)[3:-3, 3:-3]
    assert not (b & ~grown).any()                            # nothing invented on the way


def test_low_box_before_a_robot_that_starts(stroll):
    alone, both = follow(stroll, camera=False, until=2.9), follow(stroll, off(1.0, 1.0, -0.01), until=2.9)
    assert at(alone.local.state, alone.local, 0.53, 0.2) == FREE and at(both.local.state, both.local, 0.53, 0.2) == OBSTACLE
    on_box = lambda f: (np.abs(f.snapshot.points_level[:, :2] + np.asarray(f.last_scan.lio.T_world_imu)[:2, 3] - [0.58, 0.2]) < 0.08).all(1).sum()
    assert on_box(alone) == 0 and on_box(both) > 20          # the safety gate learns of it too


def test_a_camera_that_is_far_off_is_not_used(stroll):
    alone, both = follow(stroll, camera=False, until=3.5), follow(stroll, off(0.0, 6.0), until=3.5)
    assert both.near.state == "misaligned" and both.near.status()["tilt_deg"] == pytest.approx(6.0, abs=1.0)
    assert np.array_equal(alone.local.state, both.local.state) and len(alone.snapshot.points_level) == len(both.snapshot.points_level)


def test_old_pictures_are_not_used(stroll):
    alone, both = follow(stroll, camera=False, until=3.5), follow(stroll, delay=0.6, until=3.5)
    assert both.near.state == "silent" and np.array_equal(alone.local.state, both.local.state)


def test_a_picture_is_used_once():
    """Two pictures make an obstacle; a late one must not count as the second."""
    near, still = NearField(NearConfig(settle=0)), lambda t: np.eye(4)
    near.offer(1.0, np.ones((3, 3), np.float32), np.zeros(3))
    assert near.points(1.05, still, np.eye(4), _core.LocalMap()) is not None
    assert near.points(1.15, still, np.eye(4), _core.LocalMap()) is None and near.state == "aligned"
    near.offer(1.1, np.ones((3, 3), np.float32), np.zeros(3))
    assert near.points(1.25, still, np.eye(4), _core.LocalMap()) is not None


def test_feet_and_hands_are_no_obstacles():
    front = FrontEnd(g1.core_config(), session=1.0)
    body = np.asarray(g1.T_BODY_IMU)
    to_imu = lambda p: ((np.array([p]) - body[:3, 3]) @ body[:3, :3]).astype(np.float32)
    kept = lambda p: len(front.near.outside(to_imu(p), body)) == 1
    assert not kept([0.40, 0.12, -0.72]) and not kept([0.30, -0.10, -0.40]) and not kept([0.40, 0.40, -0.10])   # toes, knee, hand
    assert kept([0.50, 0.12, -0.72]) and kept([0.40, 0.60, -0.72])
