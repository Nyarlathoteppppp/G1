"""Things by name: object map, what the camera has looked at, recognising a stored map, the search itself. Synthetic data only."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.mapping.consistency import Consistency
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Guidance, Report, ScanPacket
from realtime.runtime.search import SearchConfig, SearchState, Seen
from realtime.runtime.stored import StoredMap
from realtime.semantic_memory.coverage import CoverageConfig, Looked, ViewPlace, in_picture, next_view, surfaces
from realtime.semantic_memory.depth import PatchDepth, Place, Sight, View, patch_depth
from realtime.semantic_memory.objects import Located, ObjectMap, locate
from realtime.sensors.camera_file import named_camera
from realtime.simulation.detector import SimDetector, word_vector
from realtime.simulation.world import SCENES
from realtime.vision.open_vocabulary import EMBED, Detections, RemoteDetector
from realtime.vision.worker import ModelWorker, WorkerConfig

from .conftest import feed

K = np.array([[160.0, 0, 159.5], [0, 160.0, 119.5], [0, 0, 1]])
R_WORLD_CAM = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])      # looks along x


def like(name, cos) -> np.ndarray:
    """The vector of something that resembles a thing with this name."""
    a, b = word_vector(name).astype(float), word_vector("something else").astype(float)
    b -= a * (a @ b)
    return (cos * a + np.sqrt(1 - cos ** 2) * b / np.linalg.norm(b)).astype(np.float32)


def sight(p, depth, turn=0.0) -> Sight:
    """Of a picture that was taken 1 m before the place `p`, or that shows something beside it, with this distance everywhere."""
    T = make(rot("z", turn) @ R_WORLD_CAM, np.asarray(p, float) - [1.0, 0, 0])
    return Sight(T, K, 16, np.ones((15, 20), bool), np.full((15, 20), depth, float))


def found(*names, boxes=None) -> Detections:
    n = len(names)
    return Detections(np.zeros((n, 4)) if boxes is None else np.array(boxes, float), np.full(n, 0.5), np.array([word_vector(k) if isinstance(k, str) else k for k in names]).reshape(n, EMBED),
                      np.full(n, SimDetector.shift), np.full(n, SimDetector.scale))


def patches(depth) -> PatchDepth:
    """What the LiDAR says in a picture of 15 x 20 patches of 16 px, one point in each of them."""
    depth = np.broadcast_to(depth, (15, 20)).copy()
    v, u = (np.mgrid[:15, :20] + 0.5) * 16
    ok = np.isfinite(depth)
    points = np.dstack([depth, 0 * depth, 0 * depth])
    return PatchDepth(depth=depth, points=points, count=0 * depth + 9, spread=0 * depth, valid=ok, pixels=np.column_stack([u[ok], v[ok], depth[ok]]), seen=points[ok], focal=160.0)


def at(x, y, z=0.5, size=0.3, distance=2.0) -> Located:
    return Located(np.array([x, y, z], float), size, distance)


# ---- object map -------------------------------------------------------------------------------------
def test_views_of_one_thing_are_merged():
    m = ObjectMap()
    a = m.add(1.0, found("chair", "table"), [at(2, 0), at(2.1, 0.1)], 0)
    b = m.add(2.0, found("chair"), [at(2.2, 0.0)], 3)
    assert a[0] == b[0] != a[1] and len(m) == 2                    # the same place alone does not make two things one
    k = m.get(int(a[0]))
    assert m.views[k] == 2 and 2.0 < m.position[k, 0] < 2.2 and m.owner[k] == 3 and m.last_seen[k] == 2.0
    two = m.add(3.0, found("chair", "chair"), [at(2.1, 0.0), at(2.4, 0.0)], 3)
    assert two[0] != two[1] and len(m) == 3                        # one picture shows every thing once
    assert (m.add(4.0, found("wall", "sofa"), [at(0, 0, size=9.0), None], 3) == 0).all() and len(m) == 3
    best = m.query(word_vector("table"))
    assert best[0].index == a[1] and best[0].score > 0.5 > 5 * best[1].score
    assert [r.index for r in m.query(word_vector("chair"), min_views=2)] == [a[0]] and not m.query(word_vector("table"), without=[a[1]], min_score=0.3)


def test_the_nearest_surface_in_a_box_is_the_thing():
    depth = np.full((15, 20), 6.0)
    depth[6:9, 8:11] = 2.0
    box = np.array([110.0, 80, 190, 160])
    p = locate(patches(depth), box)
    assert p.distance == 2.0 and p.center[0] == 2.0
    depth[:] = 6.0
    depth[7, 9] = 2.0                                              # a single near point is not the thing
    assert locate(patches(depth), box).distance == 6.0
    assert locate(patches(np.nan), box) is None


def test_the_edge_of_a_door_is_not_the_thing_behind_it():
    """A thing 5 m away is as small in the picture as a patch, and right beside it begins the frame of the door."""
    rng, f = np.random.default_rng(1), K[0, 0]
    def surface(u0, u1, v0, v1, z, n):
        u, v = rng.uniform(u0, u1, n), rng.uniform(v0, v1, n)
        return np.column_stack([(u - K[0, 2]) * z / f, (v - K[1, 2]) * z / f, np.full(n, z)]) @ R_WORLD_CAM.T
    points = np.vstack([surface(120, 171, 40, 200, 1.8, 2000), surface(171, 181, 98, 126, 5.4, 60), surface(150, 240, 40, 200, 7.0, 3000)])
    view = View(np.zeros((240, 320, 3), np.uint8), K, make(R_WORLD_CAM), np.ones((15, 20), bool), 16)
    p = locate(patch_depth(points, view), np.array([170.0, 97, 182, 127]))
    assert p.distance == pytest.approx(5.4) and p.center[0] == pytest.approx(5.4) and p.size < 1.0


def test_a_thing_that_is_gone_is_marked_and_stays():
    m, T = ObjectMap(), make(R_WORLD_CAM)
    i = int(m.add(0.0, found("chair"), [at(2, 0, 0, distance=3.0)], 0)[0])
    free, behind, hidden = (Sight(T, K, 16, np.ones((15, 20), bool), np.full((15, 20), d)) for d in (5.0, 2.3, 1.0))
    none = np.zeros(0, np.int64)
    for d in (behind, hidden) * 5:                                 # a wall right behind it proves nothing, nor does something in front
        m.note_missing(none, d, found())
    assert not m.missing.any()
    for _ in range(3):
        m.note_missing(none, free, found())
    assert m.missing.all() and not m.query(word_vector("chair"), missing=False) and m.query(word_vector("chair"))[0].index == i
    m.note_missing(np.array([i]), free, found())                          # there it is again
    assert not m.missing.any()
    m.far[:] = 2.2                                                 # it has never been seen from this far away
    for _ in range(5):
        m.note_missing(none, free, found())
    assert not m.missing.any()


def test_a_thing_that_is_recognised_without_a_distance_is_not_missing():
    """The rays pass a thin or dark thing, and end on the wall behind it. But the detector sees it."""
    T, none = make(R_WORLD_CAM), np.zeros(1, np.int64)
    for name, box, missing in (("chair", (150, 110, 170, 130), False), ("chair", (20, 110, 60, 130), True), ("lamp", (150, 110, 170, 130), True)):
        m = ObjectMap()
        m.add(0.0, found("chair"), [at(3.0, 0.0, 0.0, distance=6.0)], 0)
        for _ in range(4):
            m.note_missing(none, Sight(T, K, 16, np.ones((15, 20), bool), np.full((15, 20), 6.0)), found(name, boxes=[box]))
        assert m.missing[0] == missing


def test_a_thing_knows_from_which_side_it_was_seen(tmp_path):
    m = ObjectMap()
    seen = lambda x: Located(np.array([2.0, 0, 0.5]), 0.3, 2.0, np.array([x, 0.0, 1.2]))
    m.add(0.0, found("cup"), [seen(0.0)], 0), m.add(1.0, found("cup"), [seen(0.5)], 0)
    np.testing.assert_allclose(m.side, [[-1.0, 0.0]], atol=1e-6)
    m.save(tmp_path / "things.npz")
    m.reanchor([make(rot("z", np.pi / 2))])
    np.testing.assert_allclose(m.side, [[0.0, -1.0]], atol=1e-6)
    m.add(2.0, found("cup"), [at(0.0, 2.0)], 0)                    # nobody knows from where
    assert np.linalg.norm(m.side) == pytest.approx(1.0)
    for x in (4.0, 4.0):                                           # and from the other side
        m.add(3.0, found("cup"), [Located(np.array([0.0, 2.0, 0.5]), 0.3, 2.0, np.array([0.0, x, 1.2]))], 0)
    assert np.linalg.norm(m.side) < 0.5
    with np.load(tmp_path / "things.npz", allow_pickle=False) as f:
        old = {k: v for k, v in f.items() if k != "side"}
    assert not ObjectMap.from_arrays(old).side.any()               # stored by an earlier version


def test_two_things_of_a_stored_map_stay_two():
    old, new = ObjectMap(), ObjectMap()
    old.add(1.0, found("chair", "chair"), [at(2, 0), at(2.4, 0)], 0)
    new.join(old, 1)
    assert len(new) == 2 and new.views.tolist() == [1, 1]


def test_things_move_with_their_keyframe_and_into_another_map(tmp_path):
    old, new = ObjectMap(), ObjectMap()
    a = old.add(5.0, found("chair", "lamp"), [at(1, 0), at(4, 0)], 1)
    b = new.add(7.0, found("chair", "sofa"), [at(1.1, 0), at(-3, 0)], 0)
    old.refused.add((int(a[1]), "torch"))
    old.looked.add(np.array([[1.0, 2.0]]), 1, 5.0)
    new.looked.add(np.array([[3.0, 2.0]]), 0, 7.0)
    old.reanchor([np.eye(4), make(None, [0.0, 0.2, 0.0])])
    np.testing.assert_allclose(old.position[:, 1], 0.2)
    np.testing.assert_allclose(old.looked.xy, [[1.0, 2.2]])
    new.join(old, 10)
    assert len(new) == 3
    chair, lamp = new.get(int(b[0])), len(new) - 1
    assert new.views[chair] == 2 and new.last_seen[chair] == 7.0 and new.first_seen[chair] == 0.0
    assert new.owner[lamp] == 11 and new.last_seen[lamp] == 0.0 and new.refused == {(int(new.id[lamp]), "torch")}
    assert sorted(new.looked.t.tolist()) == [0.0, 7.0] and sorted(new.looked.owner.tolist()) == [0, 11]
    new.save(tmp_path / "things.npz")
    with np.load(tmp_path / "things.npz", allow_pickle=False) as f:
        back = ObjectMap.from_arrays(f)
        broken = dict(f) | {"size": f["size"][:1]}
    assert all(np.array_equal(getattr(back, k), getattr(new, k)) for k in ObjectMap.FIELDS) and back.refused == new.refused
    assert np.array_equal(back.looked.xy, new.looked.xy) and back.add(9.0, found("cup"), [at(9, 9)], 0)[0] == new.id.max() + 1
    with pytest.raises(ValueError):
        ObjectMap.from_arrays(broken)
    new.remove([int(new.id[lamp])])
    assert not new.refused


def test_the_object_map_has_a_limit():
    m = ObjectMap()
    m.cfg.max_objects = 5
    for k in range(9):
        m.add(float(k), found(f"thing {k}"), [at(3 * k, 0)], 0)
    assert len(m) == 5 and m.last_seen.min() == 4.0


# ---- what the camera has looked at --------------------------------------------------------------------
def two_walls():
    """A low wall 2 m ahead of the camera and a higher one 4 m ahead, as points of the coloured map."""
    c = _core.ColorMap(g1.core_config().color)
    for x, top in ((2.0, 0.9), (4.0, 2.0)):
        y, z = np.meshgrid(np.arange(-2, 2, 0.02), np.arange(0, top, 0.02))
        for k in range(4):
            c.insert(np.column_stack([np.full(y.size, x), y.ravel(), z.ravel()]).astype(np.float32), 0, k)
    return c


def test_a_picture_shows_what_is_in_sight():
    view, cfg = View(np.zeros((240, 320, 1), np.uint8), K, np.eye(4), np.ones((15, 20), bool), 16), CoverageConfig()
    y = np.arange(-1.5, 1.5, 0.05)
    near, far = np.column_stack([np.full(len(y), 2.0), y]), np.column_stack([np.full(len(y), 4.0), y])
    color, T = two_walls(), make(R_WORLD_CAM, [0.0, 0.0, 1.2])
    assert in_picture(view, T, near, 0.0, color, cfg).mean() > 0.9
    assert in_picture(view, T, far, 0.0, color, cfg).mean() > 0.9                                      # over the low wall
    assert not in_picture(view, make(R_WORLD_CAM, [0.0, 0.0, 0.5]), far, 0.0, color, cfg).any()          # nothing over it from down here
    assert not in_picture(view, make(rot("z", np.pi) @ R_WORLD_CAM, [0.0, 0.0, 1.2]), near, 0.0, color, cfg).any()
    assert not in_picture(view, make(R_WORLD_CAM, [-3.0, 0.0, 1.2]), near, 0.0, color, cfg).any()       # too far away to recognise anything
    view.patch_valid[:, :10] = False                                                                    # left half of the picture is empty
    assert in_picture(view, T, near, 0.0, color, cfg)[y > 0.1].sum() == 0


def test_looked_cells_keep_the_newest_time():
    s = Looked()
    s.add(np.array([[0.51, 0.52], [1.0, 1.0]]), 0, 1.0)
    s.add(np.array([[0.53, 0.54]]), 2, 5.0)
    assert len(s) == 2 and sorted(s.t.tolist()) == [1.0, 5.0]
    everything, new = s.mask((40, 40), np.zeros(2)), s.mask((40, 40), np.zeros(2), since=2.0)
    assert everything[10, 10] and everything[20, 20] and new[10, 10] and not new[20, 20]
    assert not s.mask((40, 40), np.array([50.0, 50.0])).any()


def bare_room(*boxes):
    """5 x 5 m with walls all around, the robot in the middle. `boxes`: (x0, y0, x1, y1) of obstacles [m]."""
    n = 100
    state = np.ones((n, n), np.uint8)
    state[[0, -1]] = state[:, [0, -1]] = 2
    for x0, y0, x1, y1 in boxes:
        state[round(20 * y0):round(20 * y1), round(20 * x0):round(20 * x1)] = 2
    esdf = np.maximum(0, (_core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * 0.05).astype(np.float32)
    travel = _core.cost_to_go(_core.Grid(state, esdf, 0.05, np.zeros(2)), np.array([[2.5, 2.5]]), np.zeros(1, np.float32))
    return state, esdf, np.zeros(2), 0.05, travel


def test_the_next_view_is_where_most_is_unseen():
    state, esdf, origin, cell, travel = bare_room()
    walls, empty, cfg = surfaces(state, origin, cell), _core.ColorMap(g1.core_config().color), CoverageConfig()
    assert len(walls) == 4 * 99
    looked = Looked()
    looked.add(walls[walls[:, 0] > 0.1], 0, 1.0)                   # all but the wall at x = 0
    unseen = surfaces(state, origin, cell, looked.mask(state.shape, origin))
    assert 80 < len(unseen) < 98 and (unseen[:, 0] < 0.1).all()

    def view(points, yaw):
        return next_view(points, state, esdf, origin, cell, travel, np.array([2.5, 2.5]), yaw, 0.0, 1.2, empty, cfg)
    v = view(unseen, 0.0)
    assert abs(abs(v.yaw) - np.pi) < 0.35 and v.gain > 2.5 and np.linalg.norm(v.position - 2.5) < 1.5 and (v.points[:, 0] < 0.1).all()
    assert view(unseen, np.pi).rate > v.rate                       # already facing it
    assert view(np.zeros((0, 2)), 0.0) is None and view(unseen[:5], 0.0) is None      # nothing left, or not worth a stop


def test_nobody_turns_around_in_a_doorway():
    """The robot may stand where its hands do not get around. Then it has to walk on before it can look elsewhere."""
    state, esdf, origin, cell, travel = bare_room((0, 2.45, 2.1, 2.55), (2.9, 2.45, 5, 2.55))      # a door of 0.8 m
    walls, cfg = surfaces(state, origin, cell), CoverageConfig()
    unseen = walls[(walls[:, 1] < 0.1) & (abs(walls[:, 0] - 2.5) < 1.5)]                            # a quarter turn away
    v = next_view(unseen, state, esdf, origin, cell, travel, np.array([2.5, 2.5]), 0.0, 0.0, 1.2, _core.ColorMap(g1.core_config().color), cfg)
    i, j = np.floor(v.position / cell).astype(int)
    assert v.gain > 2.0 and esdf[j, i] >= cfg.clearance and np.linalg.norm(v.position - 2.5) < 1.5


@pytest.mark.parametrize("width,beside", [(1.1, 0.0), (1.1, 0.15), (0.9, 0.0), (0.9, 0.1)])
def test_the_robot_looks_behind_itself_in_a_hallway(width, beside):
    """Nowhere is the room of a comfortable turn, but a turn works in the middle."""
    state, esdf, origin, cell, travel = bare_room((0, 0, 5, 2.5 - width / 2), (0, 2.5 + width / 2, 5, 5))
    walls, cfg = surfaces(state, origin, cell), CoverageConfig()
    unseen = walls[(walls[:, 0] < 2.0) & (abs(walls[:, 1] - 2.5) < 0.7)]
    v = next_view(unseen, state, esdf, origin, cell, travel, np.array([2.5, 2.5 + beside]), 0.0, 0.0, 1.2, _core.ColorMap(g1.core_config().color), cfg)
    assert v is not None and abs(abs(v.yaw) - np.pi) < 0.6 and v.gain > 2.0 and abs(v.position[1] - 2.5) < 0.11


@pytest.mark.parametrize("width,stays", [(1.1, True), (0.9, False)])
def test_a_turn_with_little_room_is_the_last_choice(width, stays):
    """The hallway ends in a room behind the robot. A turn in it takes almost a minute when there are only 2 cm for the hands."""
    state, esdf, origin, cell, _ = bare_room((1.4, 0, 5, 2.5 - width / 2), (1.4, 2.5 + width / 2, 5, 5))
    here = np.array([4.3, 2.5])
    travel = _core.cost_to_go(_core.Grid(state, esdf, cell, origin), here[None], np.zeros(1, np.float32))
    walls = surfaces(state, origin, cell)
    unseen = walls[(walls[:, 0] < 0.1) & (abs(walls[:, 1] - 2.5) < 0.8)]
    v = next_view(unseen, state, esdf, origin, cell, travel, here, 0.0, 0.0, 1.2, _core.ColorMap(g1.core_config().color), CoverageConfig())
    assert np.linalg.norm(v.position - here) < 1.0 if stays else v.position[0] < 1.4


# ---- the robot in a stored map ------------------------------------------------------------------------
class Oracle:
    """Answers of `MapBackend` and `ConsistencyCheck` in a fixed order."""

    def __init__(self, searches, places):
        self.searches, self.places = iter(searches), iter(places)
        self.cfg = SimpleNamespace(reloc_inlier=0.6)
        self.asked = 0

    def relocalize(self, cloud, T, check=None):
        self.asked += 1
        shift, place = next(self.searches)
        ok = shift is not None
        return SimpleNamespace(ok=ok, refused=0, T_map_imu=make(None, [shift or 0.0, 0, 0]) @ T, place=place)

    def register(self, cloud, T0):
        self.fits, self.place = next(self.places)
        return SimpleNamespace(T=T0, converged=self.fits, inlier_ratio=0.9)

    def ground_at(self, p):
        return 0.0

    def check(self, T, cloud, ground):
        return self.place


def place(common, conflict):
    return Consistency(common, conflict, 0.0, max(0.8, 0.07 * common))


@pytest.mark.parametrize("searches,places,answer,looks", [
    # Two searches agree and nothing contradicts them.
    ([(1.0, place(20, 0.2)), (1.1, place(20, 0.3))], [], 1.1, 2),
    # They do not agree, so a third one is needed.
    ([(1.0, place(20, 0.2)), (5.0, place(20, 0.2)), (5.0, place(20, 0.2))], [], 5.0, 3),
    # Too little in common for an answer from one place, and the next places confirm it.
    ([(1.0, place(3, 0.0)), (1.0, place(3, 0.0))], [(True, place(10, 0.2)), (True, place(10, 0.2))], 1.0, 4),
    # Somebody stands there: more places, a small share altogether.
    ([(1.0, place(10, 0.7)), (1.0, place(10, 0.7))], [(True, place(10, 0.6)), (True, place(10, 0.6))], 1.0, 4),
    # A wrong place: the contradictions add up on the way.
    ([(1.0, place(10, 0.7)), (1.0, place(10, 0.7))], [(True, place(10, 2.0)), (True, place(10, 2.0))], None, 3),
    # Ground that the stored map does not know says nothing, for or against.
    ([(1.0, place(10, 0.7)), (1.0, place(10, 0.7))], [(False, place(0.2, 0.0))] * 4, None, 6),
])
def test_when_a_stored_map_is_trusted(searches, places, answer, looks):
    o = Oracle(searches, places)
    s = StoredMap(None, o, None, None, None, "f")
    s._check = o.check
    got, n = None, 0
    for k in range(looks):
        assert got is None
        x = max(0, k - len(searches) + 1) * 1.5                    # the robot walks on as soon as the searches are done
        got, n = s.look(float(k), None, make(None, [x, 0, 0])), n + 1
    assert (got is None) == (answer is None) and (answer is None or got[0, 3] == pytest.approx(answer))
    if looks == 3 and answer is None:                              # refuted: it starts again from nothing, but not at once
        assert s.T is None and s.look(3.1, None, make(None, [x, 0, 0])) is None and o.asked == 2


def test_maps_of_one_run_are_kept_until_they_are_joined(run, tmp_path):
    """The odometry starts anew, the map before it is stored beside the running one and is not lost by a restart."""
    packets = run[1]
    m = feed(MapServer(g1.core_config()), packets[:40])
    first = m.frame
    for p in packets[40:60]:
        m.on_packet(ScanPacket(**{**p.__dict__, "session": 2.0}))
    assert not m.joined and m.frame != first == m.stored[0].frame
    m.save(tmp_path / "map")
    aside = tmp_path / "map" / m.stored[0].name / "grid.npz"
    when = aside.stat().st_mtime_ns
    m.save(tmp_path / "map")                                       # written once, it does not change any more
    assert aside.stat().st_mtime_ns == when and len(list((tmp_path / "map").iterdir())) == 3

    n = MapServer.load(g1.core_config(), tmp_path / "map")
    assert {s.frame for s in n.stored} == {m.frame, first} and [len(s.color) for s in n.stored] == [len(m.color), len(m.stored[0].color)]
    n.resume(Guidance(0.0, m.backend.T_map_odom, frame=m.frame), 0.0)
    assert n.frame == m.frame and [s.frame for s in n.stored] == [first] and len(n.color) == len(m.color)      # the right one of the two
    n.join(n.stored[0], np.eye(4))
    n.save(tmp_path / "map")
    assert not aside.exists() and MapServer.load(g1.core_config(), tmp_path / "map").stored[0].frame == first


# ---- the task "go to the X" --------------------------------------------------------------------------
class Task:
    """A map of the test room, a robot that arrives or not, and a detector whose pictures are made by hand."""

    def __init__(self, run, known=(), **config):
        self.m = m = feed(MapServer(g1.core_config()), run[1])
        self.t, self.pictures = 1e3, []
        m.look_with(SimpleNamespace(busy=True, poll=lambda: self.pictures.pop(0) if self.pictures else None))
        for name, p, views in known:
            for k in range(views):
                m.things.add(self.t - 10 + k, found(name), [at(*p)], 0)
        self.s = m.find("cup", self.t, SearchConfig(**config))
        state, _, origin = self.s._snapshot()
        m.things.looked.add(surfaces(state, origin, m.grid.cell), 0, self.t)          # the camera has seen all there is
        m.semantics.texts["cup"] = word_vector("cup")

    def go(self, seconds, mode="goto", see=None, view=None, boxes=None):
        """`see`: (name, position) of what every picture shows, or an empty list. `view`: what the pictures could show."""
        end = self.t + seconds
        while self.t < end and not self.s.done:
            self.t += 0.5
            self.m.report = Report(self.t, self.m.planner.goal.id if self.m.planner.goal else 0, mode)
            if see is not None:
                ids = np.array([next((int(i) for i, q in zip(self.m.things.id, self.m.things.position) if np.linalg.norm(q - p) < 0.3), 0) for _, p in see], int)
                self.m.semantics.seen.append(Seen(self.t - 0.1, np.array([p for _, p in see], float).reshape(-1, 3), found(*[n for n, _ in see], boxes=boxes), view or sight(CUP, 1.0), ids))
            self.m.background(self.t)
        return self.s.state


CUP = (6.0, -2.0, 0.0)


def test_a_known_thing_is_confirmed_from_close_by(run):
    k = Task(run, [("cup", CUP, 3), ("sofa", (0.0, 3.0, 0.0), 3)])
    assert k.go(1.0) is SearchState.APPROACHING
    g = k.m.planner.goal
    assert 0.5 < np.linalg.norm(g.position - np.array(CUP[:2])) < 2.2 and k.s.target.index == 1
    assert k.go(1.0, "arrived") is SearchState.CHECKING and not k.s.done
    assert k.go(3.0, "arrived", [("cup", CUP)]) is SearchState.FOUND
    assert k.s.status()["state"] == "found" and k.m.guidance(k.t).phrase in ("", "cup")


def test_a_wrong_thing_is_ruled_out_and_remembered(run):
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(4.0, "arrived", [("vase", CUP)])
    assert k.s.ruled_out[0][0] == 1 and k.m.things.refused == {(1, "cup")} and len(k.m.things) == 1 and not k.s.done
    again = Task(run, [("cup", CUP, 3)])
    again.m.things.refused.add((1, "cup"))
    assert again.go(1.0) in (SearchState.EXPLORING, SearchState.SCANNING)          # not the first place to go any more


@pytest.mark.parametrize("view, outcome", [(sight(CUP, 5.0, turn=np.pi), "seen from elsewhere"), (sight(CUP, 0.6), "seen from elsewhere"), (sight(CUP, 5.0), "gone"),
                                           (sight(CUP, 1.0), "refused"), (sight(CUP, np.nan), "refused")],
                         ids=["not in the picture", "somebody stands before it", "the rays go through", "something else is there", "no distance"])
def test_only_pictures_that_could_show_a_thing_count_against_it(run, view, outcome):
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    first = k.m.planner.goal.position
    k.go(4.0, "arrived", [], view)
    if outcome != "seen from elsewhere":
        assert outcome in k.s.ruled_out[0][2] or outcome == "refused"
        assert len(k.m.things) == (outcome == "refused") and k.m.things.refused == ({(1, "cup")} if outcome == "refused" else set())
        return
    assert k.s.state is SearchState.CHECKING                                       # it may come into view yet
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(24.0, "arrived", [], view)
    assert len(k.m.things) == 1 and not k.m.things.refused and not k.s.ruled_out
    k.m.planner.exhausted = True
    k.go(1.0)
    assert k.s.state is SearchState.APPROACHING and np.linalg.norm(k.m.planner.goal.position - first) > 0.7


@pytest.mark.parametrize("box, confirmed", [((150, 105, 170, 135), True), ((20, 105, 60, 135), False)], ids=["where it should be", "beside it"])
def test_a_thing_without_a_distance_is_recognised_by_its_direction(run, box, confirmed):
    """Black things and glass give the LiDAR nothing, and neither does what hangs higher than it sees."""
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(3.0, "arrived", [("cup", (np.nan,) * 3)], sight(CUP, np.nan), [box])
    assert (k.s.state is SearchState.FOUND) is confirmed


def test_what_the_check_has_found_out_is_kept(run):
    k = Task(run, [("cup", CUP, 3)])
    k.m.things.refused.add((1, "cup"))                                             # an earlier check was wrong
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(1.0)
    k.m.planner.exhausted = True
    k.go(1.0), k.go(1.0, "arrived")
    assert k.go(3.0, "arrived", [("cup", CUP)]) is SearchState.FOUND and not k.m.things.refused


def test_the_thing_beside_the_candidate_is_reported_under_its_own_place(run):
    """From afar the vase was taken for the cup. From close by the detector sees which one of the two it is."""
    beside = tuple(np.add(CUP, (0.0, 0.55, 0.0)))
    k = Task(run, [(like("cup", 0.7), CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.m.things.add(k.t, found("cup"), [at(*beside)], 0)
    assert k.s.target.index == 1 and k.go(3.0, "arrived", [("vase", CUP), ("cup", beside)]) is SearchState.FOUND
    assert k.s.target.index == 2 and np.linalg.norm(np.array(k.s.status()["candidate"]) - beside) < 0.02


def test_a_doubtful_thing_does_not_come_before_what_is_unexplored(run):
    """The robot has gone to where it hoped to see the right thing better, and still cannot get to it."""
    k = Task(run, [("cup", (9.0, 4.9, 0.0), 4), (like("cup", 0.53), CUP, 3)])       # the first one is beyond the mapped ground
    assert k.go(1.0) is SearchState.LOOKING and k.s.target.index == 1
    k.go(0.5, "arrived")
    assert k.s.target is None or k.s.target.index == 1
    for _ in range(12):                                                              # but it comes to an end, also for a thing seen once
        k.m.planner.open_frontiers, k.s.started, k.m.planner.exhausted = lambda *a: [], -np.inf, True
        k.go(1.5), k.go(1.0, "arrived"), k.go(4.0, "arrived", [])
    assert k.s.state is SearchState.UNCONFIRMED and k.s.status()["score"] > 0.5


def test_a_doubtful_thing_is_neither_found_nor_refused(run):
    """Some right things score below the limit even from close by. The operator is told where the best one is."""
    k = Task(run, [(like("cup", 0.53), CUP, 3)])
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(1.0)
    k.m.planner.exhausted = True
    k.go(1.0)
    assert k.s.state is SearchState.APPROACHING
    k.go(1.0, "arrived"), k.go(4.0, "arrived", [(like("cup", 0.54), CUP)], sight(CUP, 1.0))
    k.m.planner.exhausted = True
    k.go(5.0)
    assert k.s.state is SearchState.UNCONFIRMED and not k.m.things.refused
    s = k.s.status()
    assert 0.12 < s["score"] < 0.25 and np.linalg.norm(np.array(s["candidate"]) - CUP) < 0.1


def test_a_place_that_was_wrong_is_looked_at_once_more_in_the_end(run):
    """What was ruled out may have been the thing beside it. But not again and again: a wrong thing can get a new number."""
    for before, state in ((1, SearchState.APPROACHING), (2, SearchState.NOT_FOUND)):
        k = Task(run, [("cup", CUP, 3)])
        k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
        k.s.ruled_out += [(90 + i, np.add(CUP, [0.3, 0, 0]), "wrong") for i in range(before)]
        assert k.go(1.0) is SearchState.EXPLORING
        k.m.planner.exhausted = True
        assert k.go(1.0) is state


def test_what_cannot_be_reached_gets_a_second_chance(run):
    k = Task(run, [("cup", CUP, 3)])
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf                # there is nothing to explore or to look at again
    k.go(1.0)
    k.go(0.5, "failed")
    assert k.s.postponed and not k.s.ruled_out and k.s.state is SearchState.EXPLORING
    k.m.planner.exhausted = True
    k.go(1.0)
    assert k.s.state is SearchState.APPROACHING
    k.go(1.0, "failed")
    k.m.planner.exhausted = True
    k.go(30.0, "failed")
    assert k.s.state is SearchState.UNCONFIRMED and k.s.ruled_out and k.s.status()["candidate"] is not None       # nobody has checked it


def test_a_search_ends_when_it_cannot_go_on(run):
    for confirmed in (False, True):                                                  # also after the first picture
        k = Task(run, [("cup", CUP, 3)], silent_time=40.0)
        k.go(1.0), k.go(1.0, "arrived")
        if confirmed:
            k.go(0.5, "arrived", [("cup", CUP)], sight(CUP, 1.0))
        assert k.go(37.0, "arrived") is SearchState.CHECKING and not k.s.ruled_out  # it waits for a detector that starts again
        assert k.go(5.0, "arrived") is SearchState.UNCONFIRMED and k.s.status()["candidate"] is not None
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0)
    k.m.planner.go_to((1.0, 0.0))                                                    # another order
    assert k.go(1.0) is SearchState.CANCELLED and k.m.planner.goal is not None
    with pytest.raises(ValueError):
        k.m.find("  ", k.t)


def test_surfaces_without_a_picture_are_looked_at(run):
    k = Task(run)
    looked, walls = k.m.things.looked, surfaces(k.m.grid.state, k.m.grid.origin, k.m.grid.cell)
    left = walls[(walls[:, 1] > 3.5) & (walls[:, 0] > 4) & (walls[:, 0] < 8)]       # part of one wall
    looked._set(*(a[~np.isin(np.floor(looked.xy / 0.05) @ [1e4, 1], np.floor(left / 0.05) @ [1e4, 1])] for a in (looked.xy, looked.owner, looked.t)))
    k.m.planner.open_frontiers = lambda *a: []
    assert k.go(1.0) is SearchState.SCANNING
    g = k.m.planner.goal
    assert 0.3 < g.yaw < 2.9 and g.position[1] < 3.5 and k.s._view.gain > 1.5
    n = len(looked)
    k.go(1.0, "arrived", [])
    assert k.s.state is SearchState.EXPLORING and len(looked) == n                   # not tried for ever, but nobody has seen it


@pytest.mark.parametrize("seen,outcome", [(1.0, SearchState.NOT_FOUND), (0.6, SearchState.UNCONFIRMED)])
def test_not_found_is_only_said_when_everything_has_been_looked_at(run, monkeypatch, seen, outcome):
    """In a hallway without room for a turn, or behind something that cannot be passed, the thing may well be."""
    k = Task(run)
    looked = k.m.things.looked
    n = round(seen * len(looked))
    looked._set(looked.xy[:n], looked.owner[:n], looked.t[:n] + 0.1)               # in this task
    monkeypatch.setattr("realtime.runtime.search.next_view", lambda *a: None)
    k.m.planner.open_frontiers = lambda *a: []
    assert k.go(15.0) is outcome and k.s.status()["looked_at"] == pytest.approx(seen, abs=0.04) and k.s.status()["candidate"] is None


def test_things_above_and_below_are_looked_at_from_further_away(run):
    away = {}
    for height in (0.0, 1.2, 1.9):
        k = Task(run)
        k.m.semantics.floor_angle, k.m.semantics.ceiling_angle = 0.6, 0.25           # as a camera that looks 10 degrees down
        p = np.array([8.0, 3.9, k.m.ground() + height])
        k.m.things.add(k.t, found("cup"), [at(*p)], 0), k.m.things.add(k.t, found("cup"), [at(*p)], 0)
        assert k.go(1.0) is SearchState.APPROACHING
        away[height] = np.linalg.norm(k.m.planner.goal.position - p[:2])
    assert away[1.2] < 1.4 < 1.8 < away[0.0] < 2.8 < 3.3 < away[1.9] < 4.8


def test_a_large_unknown_area_costs_nothing(run, monkeypatch):
    """Twice a second the ways to all places are computed. Over ground that nobody knows they lead nowhere."""
    k, most = Task(run), []
    flood = _core.cost_to_go

    def counted(grid, *a):
        out = flood(grid, *a)
        most.append(np.isfinite(out).mean())
        return out
    k.m.things.looked._set(np.zeros((0, 2)), np.zeros(0, np.int32), np.zeros(0))
    k.m.grid.snapshot(include=[(60.0, 0.0)])
    monkeypatch.setattr(_core, "cost_to_go", counted)
    assert k.go(1.0) is SearchState.SCANNING
    known = (k.m.grid.state > 0).mean()
    assert most and max(most) < 1.2 * known < 0.3


@pytest.mark.parametrize("room", [0.44, 0.9])
def test_a_turn_that_did_not_work_is_not_tried_again_with_as_little_room(run, monkeypatch, room):
    """Where there was plenty of room it has failed for another reason, and narrow hallways are still worth a look."""
    k, asked = Task(run), []

    def view(unseen, state, esdf, origin, cell, travel, start, yaw, ground, eye, color, c):
        asked.append(c.clearance)
        return ViewPlace(np.array(start[:2]) + 0.1, 0.0, 2.0, 1.0, np.array(start[:2]) + [[3.0, 0.0]], room)
    monkeypatch.setattr("realtime.runtime.search.next_view", view)
    assert k.go(1.0) is SearchState.SCANNING and k.go(1.0, "failed") is SearchState.SCANNING
    assert asked[0] <= room < asked[-1] < room + 0.05 if room < 0.55 else asked[-1] == asked[0]


def test_a_picture_knows_what_it_could_have_shown(run):
    m, answers = MapServer(g1.core_config()), []
    cam = named_camera("forward", (320, 240))
    detector = SimpleNamespace(busy=False, submit=lambda image, t, phrases: answers.append((t, found("cup", boxes=[(300, 200, 340, 260)]), {})) or True,
                               poll=lambda: answers.pop() if answers else None)
    m.look_with(detector)
    feed(m, run[1][:-8])
    p, picture = run[1][-9], np.full((240, 320, 3), 90, np.uint8)
    answers.clear()
    m.on_image(1, cam, picture, p.t, force=True)                                     # only the first camera looks where the robot goes
    assert not answers
    m.semantics._last = None
    m.on_image(0, cam, picture, p.t, force=True)
    assert len(answers) == 1
    pictures = len(m.semantics.seen)
    feed(m, run[1][-8:])
    s = m.semantics.seen[-1].sight
    x = (m.backend.T_map_odom @ p.T_odom_imu)[0, 3]
    assert len(m.semantics.seen) == pictures + 1 and 7.0 < x < 10.0
    places = np.array([[14.0, 0.0, 0.0], [12.0, 0.0, 0.0], [16.0, 0.0, 0.0], [x - 2, 0.0, 0.0]])       # the wall, before it, behind it, behind the robot
    assert [s.at(q[None], np.array([0.3]))[0] for q in places] == [Place.OPEN, Place.EMPTY, Place.HIDDEN, Place.OUTSIDE]
    k = m.things.get(1)
    assert k is not None and m.things.side[k][0] < -0.9 and m.semantics.ceiling_angle < 0.6 < m.semantics.floor_angle


# ---- detector in its own process ----------------------------------------------------------------------
def test_detector_process_answers_late_and_with_the_words():
    d = RemoteDetector(ModelWorker(WorkerConfig("detector", "realtime.simulation.detector:ColorModel", {"scene": "office", "delay": 0.05}, max_age=20.0, threads=1)))
    try:
        end = time.monotonic() + 40
        while d.busy and time.monotonic() < end:
            time.sleep(0.05)
        colour = next(i for i in SCENES["office"]().items if i.label == "extinguisher")
        x = np.zeros((240, 320, 3), np.uint8)
        x[60:140, 100:150] = 255 * np.sqrt(np.add(colour.color_a, colour.color_b)[::-1] / 2)
        t0 = time.monotonic()
        assert d.submit(x, t0, ["extinguisher", "plant"]) and d.busy and not d.submit(x, t0, [])
        r = None
        while r is None and time.monotonic() < end:
            time.sleep(0.01)
            r = d.poll()
        t, seen, words = r
        assert t == t0 and set(words) == {"extinguisher", "plant"} and not d.busy
        k = int(seen.scores(words["extinguisher"])[:, 0].argmax())
        assert seen.scores(words["extinguisher"])[k, 0] > 0.5 > 5 * seen.scores(words["plant"])[k, 0]
        np.testing.assert_allclose(seen.boxes[k], [100, 60, 150, 140], atol=2)
    finally:
        d.close()


def test_line_of_sight_in_the_coloured_map():
    c, eye = two_walls(), np.array([0.0, 0.0, 0.4])
    d = c.first_solid(eye, np.array([[2.0, 0.0, 0.4], [4.0, 0.0, 0.4], [-3.0, 0.0, 0.4]], np.float32), 0.35, 2)
    assert d[0] == -1 and d[1] == pytest.approx(2.0, abs=0.06) and d[2] == -1       # what stands at the end of the line is not in the way
    assert c.sees(eye, np.array([2.0, 0.0, 0.4]), 0.35) and not c.sees(eye, np.array([4.0, 0.0, 0.4]), 0.35)
