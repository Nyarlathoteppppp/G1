"""Places that an operator has closed: on the grids, in front of the safety gate, along with the map, and in the processes.
Synthetic data only."""
import time
from types import SimpleNamespace

import numpy as np
import pytest

from realtime import _core
from realtime.config import g1
from realtime.geometry import inv, make, rot, transform
from realtime.mapping.global_grid import DROP, FREE, GlobalGrid
from realtime.mapping.no_go import MARGIN, Area, Fence, NoGo, close
from realtime.navigation.navigator import GlobalPlanner, LocalNavigator, NavigatorConfig
from realtime.runtime import app
from realtime.runtime.front import FrontEnd
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import Goal, Guidance, LocalView, Report
from realtime.runtime.processes import Mapping
from realtime.semantic_memory.coverage import surfaces
from realtime.semantic_memory.resolve import Target, resolve

from .test_safety_and_planner import Room, active, settle
from .test_stored_maps import D2, again, quick

LINE = np.array([[1.0, -1.0], [1.0, 1.0]])
CORNER = np.array([[0, 0], [2, 0], [2, 1], [1, 1], [1, 2], [0, 2]], float)      # an L


def cells(*areas, size=6.0, margin=MARGIN):
    """Centres of the cells that are closed in a room of free ground, and of those that are not."""
    r = Room(size)
    close(r.state, r.origin, r.cell, [Area(f"a{k}", np.asarray(p, float)) for k, p in enumerate(areas)], margin)
    y, x = np.nonzero(r.state == DROP)
    v, u = np.nonzero(r.state == FREE)
    assert len(x) + len(u) == r.state.size
    return (np.column_stack([x, y]) + 0.5) * r.cell + r.origin, (np.column_stack([u, v]) + 0.5) * r.cell + r.origin


def distance_to(points, p):
    """Of the points p to the closed or, for two points, open polygon; the plain way."""
    ends = np.vstack([points, points[:1]]) if len(points) > 2 else points
    out = np.full(len(p), np.inf)
    for a, b in zip(ends[:-1], ends[1:]):
        u = np.clip((p - a) @ (b - a) / max(1e-12, (b - a) @ (b - a)), 0, 1)
        out = np.minimum(out, np.linalg.norm(p - a - u[:, None] * (b - a), axis=1))
    return out


# ---- shapes -----------------------------------------------------------------------------------------------
@pytest.mark.parametrize("ends", [LINE, LINE[:, ::-1], [[-1.3, -0.9], [1.9, 1.24]], [[-9.0, 0.2], [9.0, 0.7]]], ids=["across", "along", "slanting", "longer than the window"])
def test_a_line_closes_a_band_without_a_gap(ends):
    ends = np.asarray(ends, float)
    shut, free = cells(ends)
    assert distance_to(ends, shut).max() <= MARGIN + 0.03 and distance_to(ends, free).min() > MARGIN
    # Nobody slips through between two cells.
    r = Room()
    close(r.state, r.origin, r.cell, [Area("a", ends)])
    along = ends[0] + np.linspace(0, 1, 500)[:, None] * (ends[1] - ends[0])
    x, y = np.floor((along - r.origin) / r.cell).astype(int).T
    ok = (x >= 0) & (y >= 0) & (x < r.state.shape[1]) & (y < r.state.shape[0])
    assert ok.any() and (r.state[y[ok], x[ok]] == DROP).all()


def test_an_area_is_closed_inside_and_a_little_around():
    from scipy.spatial import Delaunay

    shut, free = cells(CORNER)
    inside = lambda p: ((p > 0) & (p < [2, 1])).all(1) | ((p > 0) & (p < [1, 2])).all(1)
    assert inside(shut).any() and not inside(free).any()
    assert distance_to(CORNER, shut[~inside(shut)]).max() <= MARGIN + 0.03 and distance_to(CORNER, free).min() > MARGIN
    # The same the other way round, with a corner outside of the window, and entirely outside of it.
    assert np.array_equal(cells(CORNER[::-1])[0], shut)
    big = np.array([[-20, -20], [1.0, -20], [1.0, 1.0], [-20, 1.0]], float)
    shut, free = cells(big)
    assert (Delaunay(big).find_simplex(free) < 0).all() and len(shut) > 5000
    assert not len(cells(CORNER + 50)[0])


def test_what_is_known_besides_stays():
    r = Room().box(2.0, -3, 2.1, 3)
    r.state[:, :10] = 0
    before = r.state.copy()
    close(r.state, r.origin, r.cell, [Area("glass", LINE)])
    changed = r.state != before
    assert changed.any() and (r.state[changed] == DROP).all() and (r.state[before == 2] == 2).all()


def test_only_an_area_has_an_inside():
    a, line = Area("a", CORNER), Area("b", LINE)
    assert a.contains([0.5, 1.5]) and a.contains([1.5, 0.5]) and not a.contains([1.5, 1.5]) and not a.contains([-0.1, 0.5])
    assert not line.contains([1.0, 0.0])


def test_corners_that_are_not_in_order_are_noticed():
    square = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
    assert Area("a", square[[0, 2, 1, 3]]).tangled() and Area("a", square[[0, 1, 3, 2]]).tangled()
    assert not any(Area("a", p).tangled() for p in (square, square[::-1], square[:3], CORNER, LINE))


# ---- with the map ----------------------------------------------------------------------------------------
def test_every_corner_goes_with_the_place_from_which_it_was_marked():
    """Both keyframes see the wall. Later another one comes much closer, but it does not know how this place lay when it was marked."""
    n = NoGo()
    n.add("glass", [[0.0, 2.0], [9.0, 2.0]], np.array([[0.0, 0.0], [10.0, 0.0]]))
    up, left = make(None, [0, 0.5, 0]), make(rot("z", 0.1), [-0.3, 0, 0])
    n.reanchor([up, left, make(None, [5.0, 5.0, 0.0])])
    np.testing.assert_allclose(n.areas()[0].points, [[0.0, 2.5], transform(left, np.array([[9.0, 2.0, 0.0]]))[0, :2]])
    # Before the first keyframe is complete there is only one correction, that of the place where the robot is.
    n = NoGo()
    n.add("glass", LINE, np.zeros((0, 2)))
    n.reanchor([up])
    np.testing.assert_allclose(n.areas()[0].points, LINE + [0, 0.5])


def test_areas_of_two_maps_come_together():
    a, b = NoGo(), NoGo()
    a.add("glass", LINE, np.zeros((1, 2)))
    b.add("glass", LINE + 3, np.zeros((1, 2)))
    b.add("lab", CORNER, np.array([[9.0, 9.0], [0.0, 0.0]]))
    a.join(b, 4)
    assert [k.name for k in a.areas()] == ["glass", "glass (2)", "lab"] and len(b.areas()) == 2
    I, away = np.eye(4), make(None, [7.0, 0, 0])
    a.reanchor([I, I, I, I, I, away])                              # keyframe 1 of the other map is number 5 now
    np.testing.assert_allclose(a.areas()[2].points, CORNER + [7, 0])
    np.testing.assert_allclose(a.areas()[1].points, LINE + 3)
    c = NoGo.from_arrays({k: np.asarray(v) for k, v in a.arrays().items()})
    c.reanchor([I, I, I, I, I, inv(away)])
    np.testing.assert_allclose(c.areas()[2].points, CORNER)
    assert c.remove("lab") and not c.remove("lab") and [k.name for k in c.areas()] == ["glass", "glass (2)"]
    assert not NoGo.from_arrays(NoGo().arrays()).areas()


# ---- routes ----------------------------------------------------------------------------------------------
def hall(doors=(-2.0, 2.0)):
    """12.8 m of floor, a wall at x = 2 with openings of 1.2 m, as a local view and as a grid."""
    room = Room(12.8).box(2.0, -6.4, 2.1, 6.4)
    for y in doors:
        room.box(2.0, y - 0.6, 2.1, y + 0.6, value=1)
    local = LocalView(0.0, room.state, np.zeros(room.state.shape, np.float32), room.esdf(), room.origin, SimpleNamespace(cell=0.05, moving_speed=0.35), [])
    grid = GlobalGrid()
    grid.add(grid.make_patch(0, local, np.eye(4)), np.eye(4))
    return grid, local


def route(areas, goal=(4.0, -1.5)):
    grid, local = hall()
    p = GlobalPlanner(NavigatorConfig())
    p.go_to(goal)
    p.update(1.0, grid, local, np.eye(4), np.eye(4), np.zeros(2), Report(0.0), areas)
    return p.path


def test_the_route_leads_around_what_is_closed():
    straight, around = route([]), route([Area("glass", np.array([[2.05, -2.8], [2.05, -1.2]]))])
    at = lambda path: np.interp(2.05, path[:, 0], path[:, 1])
    assert at(straight) < -1.4 and at(around) > 1.4
    both = route([Area("glass", np.array([[2.05, -2.8], [2.05, -1.2]])), Area("rope", np.array([[1.8, 1.2], [1.8, 2.8]]))])
    assert abs(at(both)) > 6.4                                      # through the unknown, past the end of the wall
    # The areas are not written into the map: when they are opened again, the way is free.
    grid, local = hall()
    grid.snapshot(grid.make_patch(-1, local, np.eye(4)), np.eye(4), closed=[Area("a", CORNER)])
    assert not (grid.state == DROP).any() and not (local.state == DROP).any()


def test_what_is_closed_is_no_wall_to_look_at_and_hides_nothing():
    """An extinguisher behind a rope: the robot stops before the rope and looks across it. The rope itself is not a surface that
    still needs a picture."""
    room = Room(8.0).box(1.4, -0.1, 1.6, 0.1)
    state = room.state.copy()
    close(state, room.origin, room.cell, [Area("rope", np.array([[0.4, -1.1], [2.6, -1.1], [2.6, 1.1], [0.4, 1.1]]))])
    esdf = (np.maximum(0, _core.distance_transform((state >= 2).astype(np.uint8)) - 0.5) * room.cell).astype(np.float32)
    r = resolve(1, [Target(np.array([1.5, 0.0, 1.0]), 0.1, 0.9, "extinguisher")], np.array([-2.0, 0.0]), state, esdf, room.origin, room.cell)
    assert r.ok and not Area("", np.array([[0.4, -1.1], [2.6, -1.1], [2.6, 1.1], [0.4, 1.1]])).contains(r.position)
    assert len(surfaces(state, room.origin, room.cell)) == 0 and len(surfaces(room.state, room.origin, room.cell)) > 0


# ---- close to it -----------------------------------------------------------------------------------------
def drive(area, start, goal, seconds=25.0, T_map_odom=np.eye(4), planner=True, along=None):
    """A robot whose sensors see nothing but free floor. It walks to a goal behind the area, with or without the local planner."""
    nav, room, q, v, seen = LocalNavigator(NavigatorConfig()), Room(12.8), np.array(start, float), np.zeros(3), []
    fence, gate, view = Fence([area], inv(T_map_odom)), active(), room.view()
    route_ = np.array([start[:2], goal], float) if along is None else np.array(along, float)
    for k in range(int(50 * seconds)):
        t = 1.22 + 0.02 * k
        T = make(rot("z", q[2]), [*q[:2], 0.0])
        if k % 5 == 0:
            nav.accept(Guidance(t, np.eye(4), Goal(1, np.array(goal, float)), route_))
            want = nav.step(t, fence.on(view), T, v, 0.15).command if planner else np.array([0.5, 0.0, 0.0])
        out = settle(gate, now=t - 0.02, steps=1, command=want, points_body=fence.points(T), velocity=v, points_age=0.1)
        v = v + (out.command - v) * np.array([0.056, 0.056, 0.125])
        q += 0.02 * np.array([*(T[:2, :2] @ v[:2]), v[2]])
        seen.append((*q, *out.command))
    return np.array(seen), out


def hull(q):
    """Outline of the robot at the poses q, in the odometry frame (n, m, 2)."""
    c = g1.core_config().safety
    p = np.array([[x, y] for x in np.linspace(-c.rear, c.front, 9) for y in (-c.side, c.side)])
    cs, sn = np.cos(q[:, 2:3]), np.sin(q[:, 2:3])
    return np.stack([q[:, :1] + cs * p[:, 0] - sn * p[:, 1], q[:, 1:2] + sn * p[:, 0] + cs * p[:, 1]], 2)


@pytest.mark.parametrize("ends", [[[2.0, -4.0], [2.0, 4.0]], [[1.0, -4.0], [3.5, 4.0]], [[2.0, -0.15], [2.0, 0.15]]], ids=["across", "slanting", "a short one"])
def test_the_gate_alone_stops_the_robot_before_a_line(ends):
    """Whatever the planner wants. The gate sees the line like a row of posts."""
    ends = np.array(ends)
    q, out = drive(Area("glass", ends), (0, 0, 0), (5, 0), 12.0, planner=False)
    assert "protective_stop" in out.reasons and np.abs(q[-100:, 3:]).max() < 0.01
    normal = np.array([ends[1, 1] - ends[0, 1], ends[0, 0] - ends[1, 0]]) / np.linalg.norm(ends[1] - ends[0])
    ahead = hull(q) @ normal - ends[0] @ normal
    assert -0.45 < ahead.max() < -0.02                             # it has come close, and not over it


def test_the_planner_goes_around_a_line_and_the_gate_does_not_mind():
    """The route is older than the line and leads through it."""
    line = Area("glass", np.array([[2.0, -1.0], [2.0, 0.6]]))
    q, out = drive(line, (0, 0, 0), (4.0, 0.0))
    assert np.linalg.norm(q[-1, :2] - [4.0, 0.0]) < 0.35
    h = hull(q).reshape(-1, 2)
    assert distance_to(line.points, h).min() > 0.05


def test_areas_are_where_the_map_says():
    """The map is turned and moved against the odometry."""
    T_map_odom = make(rot("z", 0.8), [3.0, -2.0, 0.0])
    ends = np.array([[2.0, -4.0], [2.0, 4.0]])
    in_map = transform(T_map_odom, np.column_stack([ends, [0, 0]]))[:, :2]
    q, out = drive(Area("glass", in_map), (0, 0, 0), (5, 0), 12.0, T_map_odom, planner=False)
    assert "protective_stop" in out.reasons and 1.0 < q[-1, 0] < 1.61
    shut = Fence([Area("glass", in_map)], inv(T_map_odom)).on(Room(12.8).view())
    x = (np.nonzero(shut.state == DROP)[1] + 0.5) * 0.05 - 6.4
    assert 1.85 < x.min() and x.max() < 2.15 and shut.esdf[128, 128] == pytest.approx(1.85, abs=0.06)


def test_nothing_is_copied_when_nothing_is_closed_nearby():
    view = Room(12.8).view()
    assert Fence([], np.eye(4)).on(view) is view and Fence([Area("far", LINE + 90)], np.eye(4)).on(view) is view
    assert not len(Fence([], np.eye(4)).points(np.eye(4))) and Fence([], np.eye(4)).inside(np.zeros(2)) == ""


def test_a_robot_that_is_inside_stands_until_somebody_leads_it_out():
    """The map has been corrected, or the robot was carried there. The way out may lead through the glass."""
    s = active()
    out = settle(s, steps=5, command=(0.4, 0, 0), no_go=True)
    assert out.state.value == "hold" and not out.command.any() and "no_go_area" in out.reasons
    assert settle(s, now=1.4, steps=60, command=(0.4, 0, 0)).state.value == "active"
    fence = Fence([Area("lab", CORNER)], np.eye(4))
    assert fence.inside(np.array([0.5, 0.5])) == "lab" and fence.inside(np.array([1.5, 1.5])) == ""


# ---- the two halves --------------------------------------------------------------------------------------
def test_areas_survive_the_buffer():
    g = Guidance(3.0, np.eye(4), no_go=[Area("玻璃门", LINE), Area("lab", CORNER)])
    h = Guidance.read(g.buffer()).no_go
    assert [a.name for a in h] == ["玻璃门", "lab"]
    np.testing.assert_array_equal(h[1].points, CORNER)
    assert Guidance.read(Guidance(3.0, np.eye(4)).buffer()).no_go == []


def test_the_control_half_keeps_the_areas_of_its_last_news(run):
    """The mapping process has died. The robot stands soon, but the operator may still turn it or arm it again."""
    data, front, k = run[0], FrontEnd(g1.core_config(), session=1.0), 0
    for scan in data.scans[:25]:
        j = np.searchsorted(data.imu[:, 0], scan.t_end + 0.012)
        front.on_imu(data.imu[k:j])
        k = j
        front.on_scan(scan)
    t = scan.t_end
    p = front.body_pose(t)[0][:2, 3]
    ahead = Area("glass", p + np.array([[1.0, -1.0], [1.0, 1.0]]))
    front.guidance = Guidance(t, np.eye(4), None, session=2.0, no_go=[ahead])
    front.plan(t)
    front.guard(t)
    assert not front.last_safety.reasons.count("no_go_area") and not len(front.fence.points(np.eye(4)))        # of another odometry
    around = Area("lab", p + np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]))
    front.guidance = Guidance(t, np.eye(4), None, session=1.0, no_go=[ahead, around])
    front.plan(t)
    assert "no_go_area" in front.guard(t).reasons
    points = []
    step = front.safety.step
    front.safety.step = lambda x: (points.append(x.points_body), step(x))[1]
    front.guidance = Guidance(t, np.eye(4), None, session=1.0, no_go=[ahead])
    front.plan(t), front.guard(t)
    front.guidance = Guidance(t, np.eye(4), None, session=1.0)
    front.plan(t), front.guard(t)
    assert len(points[0]) > len(points[1]) and "no_go_area" not in front.last_safety.reasons


def test_marking_a_place(run):
    m = MapServer(g1.core_config())
    with pytest.raises(ValueError, match="scan"):
        m.forbid("glass", LINE)
    quick(run[1][:30], m)
    here = m.T_map_body()[:2, 3]
    m.forbid("glass", LINE + here + [1, 0])
    for bad, why in (((" ", LINE), "name"), (("glass", LINE), "already"), (("a", LINE[:1]), "two"), (("a", [[1, 1], [1, 1.01]]), "small"), (("a", [[0, np.nan], [1, 1]]), "finite"),
                     (("a", LINE + 900), "away"), (("a", here + [[-1, -1], [1, -1], [1, 1], [-1, 1]]), "robot"), (("a", here + [[0.0, -1], [0.0, 1]]), "robot"),
                     (("a", np.zeros((3, 3))), "an x and a y"), (("a", here + [[2, 0], [3, 1], [3, 0], [2, 1]]), "order")):
        with pytest.raises(ValueError, match=why):
            m.forbid(*bad)
    assert [a.name for a in m.guidance(1.0).no_go] == ["glass"]
    m.allow("glass")
    assert not m.guidance(1.0).no_go
    with pytest.raises(ValueError, match="no area"):
        m.allow("glass")


def test_a_loop_closure_takes_the_areas_along(run):
    m = quick(run[1][:90], MapServer(g1.core_config()))
    n = len(m.backend.keyframes)
    assert n >= 3
    first, last = m.backend.keyframes[0].T_map_imu[:2, 3], m.backend.keyframes[-1].T_map_imu[:2, 3]
    m.forbid("glass", [first + [0, 1.5], last + [0, 1.5]])
    corrections = [make(None, [0.0, 0.1 * k, 0.0]) for k in range(n + 1)]
    m.apply_corrections(corrections)
    np.testing.assert_allclose(m.no_go.areas()[0].points, [first + [0, 1.5], last + [0, 1.5 + 0.1 * (n - 1)]])


def test_areas_are_stored_with_the_map_and_hold_as_soon_as_it_is_recognised(run, tmp_path):
    m = quick(run[1][:45])
    glass = np.array([[1.0, 1.5], [3.0, 1.5]])
    m.forbid("glass", glass)
    m.save(tmp_path / "office")
    n = quick(again(run[1][45:60], D2, 2.0), MapServer.load(g1.core_config(), tmp_path / "office"))
    n.forbid("here", [[9.0, 9.0], [9.0, 8.0]])
    assert [a.name for a in n.guidance(1.0).no_go] == ["here"] and n.waiting_areas == ["glass"]
    # The running map comes into the frame of the stored one, and what has been marked in it as well.
    n.join(n.stored[0], inv(D2))
    names = {a.name: a.points for a in n.guidance(1.0).no_go}
    assert set(names) == {"glass", "here"} and n.waiting_areas == []
    np.testing.assert_allclose(names["glass"], glass, atol=1e-9)
    np.testing.assert_allclose(names["here"], transform(inv(D2), np.array([[9.0, 9.0, 0], [9.0, 8.0, 0]]))[:, :2], atol=1e-9)
    # The other way round: the map that knows the frame of the coordinates stays where it is.
    n.save(tmp_path / "both")
    k = MapServer.load(g1.core_config(), tmp_path / "both")
    assert sorted(k.waiting_areas) == ["glass", "here"]
    quick(again(run[1][60:70], D2, 3.0), k)
    k.home = k.frame
    k.join(k.stored[0], inv(D2))
    names = {a.name: a.points for a in k.guidance(1.0).no_go}
    np.testing.assert_allclose(names["glass"], transform(D2, np.array([[1.0, 1.5, 0], [3.0, 1.5, 0]]))[:, :2], atol=1e-9)


def test_an_odometry_that_starts_anew_does_not_lose_the_areas(run):
    m = quick(run[1][:45])
    m.forbid("glass", [[1.0, 1.5], [3.0, 1.5]])
    quick(again(run[1][45:50], D2, 2.0), m)
    assert not m.guidance(1.0).no_go and m.waiting_areas == ["glass"]


def test_a_new_mapping_process_takes_the_areas_from_the_last_guidance(run, tmp_path):
    """The autosave is older than the last mark, and there may be none at all."""
    m = quick(run[1][:45])
    m.forbid("glass", [[1.0, 1.5], [3.0, 1.5]])
    m.save(tmp_path / "live")
    m.allow("glass")
    m.forbid("rope", [[5.0, 1.5], [6.0, 1.5]])
    left = Guidance.read(m.guidance(1e3).buffer())
    for n in (MapServer(g1.core_config()), MapServer.load(g1.core_config(), tmp_path / "live", own=True)):
        n.resume(left, 1e3)
        quick(run[1][45:50], n)
        assert [a.name for a in n.guidance(1e3).no_go] == ["rope"] and n.waiting_areas == []
        np.testing.assert_allclose(n.no_go.areas()[0].points, [[5.0, 1.5], [6.0, 1.5]], atol=1e-9)


# ---- the operator ----------------------------------------------------------------------------------------
@pytest.fixture
def mapping():
    made = []

    def start(**kw):
        made.append(Mapping(g1.core_config(), prefix=f"nogo{time.monotonic_ns()}_", **kw))
        made[-1].answers = []
        made[-1].inbox.reply = lambda q, a: made[-1].answers.append(a)
        return made[-1]
    yield start
    for m in made:
        m.close()


def test_the_operator_marks_and_opens(run, mapping):
    m = mapping()
    ask = lambda **q: (m._request(q), m.answers[-1])[1]
    assert not ask(do="forbid", name="glass", points=[1, 1.5, 3, 1.5])["ok"]
    quick(run[1][:30], m.map)
    assert ask(do="forbid", name="glass", points=[1, 1.5, 3, 1.5]) == {"ok": True, "no_go": ["glass"]}
    assert "pairs" in ask(do="forbid", name="odd", points=[1, 1.5, 3])["error"]
    here = m.map.T_map_body()[:2, 3]
    x0, y0 = here + [2.0, -0.5]
    assert ask(do="forbid", name="lab", points=[x0, y0, x0 + 1, y0, x0 + 1, y0 + 1, x0, y0 + 1])["ok"]
    a = ask(do="goto", x=x0 + 0.5, y=y0 + 0.5)
    assert not a["ok"] and "lab" in a["error"]
    assert ask(do="status")["no_go"] == [{"name": "glass", "points": [[1.0, 1.5], [3.0, 1.5]]}, {"name": "lab", "points": np.round([[x0, y0], [x0 + 1, y0], [x0 + 1, y0 + 1], [x0, y0 + 1]], 2).tolist()}]
    assert ask(do="allow", name="lab") == {"ok": True, "no_go": ["glass"]} and ask(do="goto", x=x0 + 0.5, y=y0 + 0.5)["ok"]
    assert not ask(do="allow", name="lab")["ok"]


def test_a_mark_is_stored_at_once(run, mapping, tmp_path):
    m = mapping(autosave=str(tmp_path / "live"), autosave_period=1e6)
    quick(run[1][:30], m.map)
    m.step(), m._write_all()
    assert not (tmp_path / "live").exists()
    m._request({"do": "forbid", "name": "glass", "points": [1, 1.5, 3, 1.5]})
    m.step(), m._write_all()
    assert MapServer.load(g1.core_config(), tmp_path / "live").waiting_areas == ["glass"]


def test_nobody_walks_off_while_the_marks_of_the_stored_map_do_not_hold(run, mapping, tmp_path):
    m = quick(run[1][:45])
    m.save(tmp_path / "plain")
    m.forbid("glass", [[1.0, 1.5], [3.0, 1.5]])
    m.save(tmp_path / "marked")
    for name, ok in (("plain", True), ("marked", False)):
        p = mapping(stored=str(tmp_path / name))
        quick(again(run[1][45:60], D2, 2.0), p.map)
        p.map.look_with(lambda *a: None)
        for q in ({"do": "explore"}, {"do": "find", "phrase": "chair"}):
            p._request(q)
            assert p.answers[-1]["ok"] is ok, (name, q, p.answers[-1])
            if not ok:
                assert "glass" in p.answers[-1]["error"]
            p._request(q | {"here": True})
            assert p.answers[-1]["ok"]
        assert p.status()["no_go_waiting"] == ([] if ok else ["glass"])
        p.map.join(p.map.stored[0], inv(D2))
        p._request({"do": "explore"})
        assert p.answers[-1]["ok"]


@pytest.mark.parametrize("words,sent", [
    (["forbid", "glass door", "1", "-2.5", "3", "4"], {"do": "forbid", "name": "glass door", "points": [1.0, -2.5, 3.0, 4.0], "here": False}),
    (["forbid", "lab", "-1", "-2", "3", "4", "-.5", "6", "--here"], {"do": "forbid", "name": "lab", "points": [-1.0, -2.0, 3.0, 4.0, -0.5, 6.0], "here": True}),
    (["allow", "lab"], {"do": "allow", "name": "lab"}), (["explore", "--here"], {"do": "explore", "label": "", "here": True}),
    (["find", "fire extinguisher"], {"do": "find", "phrase": "fire extinguisher", "here": False}),
    (["goto", "1", "-2", "--here"], {"do": "goto", "x": 1.0, "y": -2.0, "yaw": None, "here": True})])
def test_the_command_line_says_it_to_the_mapping_process(monkeypatch, capsys, words, sent):
    asked = []
    monkeypatch.setattr(app, "ask", lambda to, m, *_: asked.append((to, m)) or {"ok": True})
    assert app.main(words) == 0 and asked == [("mapping", sent)]


@pytest.mark.parametrize("marked", [False, True])
def test_glass_in_simulation(marked):
    """The whole system in a hall with a glass wall. The LiDAR looks through it, and only a mark keeps the robot from walking into it."""
    from realtime.simulation.closed_loop import ClosedLoop, RunConfig
    from realtime.simulation.world import SCENES

    world = SCENES["glass"]()
    world.start = (1.5, 0.0, 0.0)
    r = ClosedLoop(world, RunConfig(0, 45.0 if marked else 13.0, forbid=marked)).run()
    if marked:
        assert r["success"] and not r["collisions"] and r["min_clearance_m"] > 0.35, r
    else:
        assert [c["what"] for c in r["collisions"]] == ["glass"] and r["collisions"][0]["approach"] > 0.3, r


def test_the_page_gets_the_areas(run):
    from realtime.visualization.live import LiveView

    m = quick(run[1][:30])
    m.forbid("glass", [[1.0, 1.5], [3.0, 1.5]])
    core = SimpleNamespace(map=m, last_nav=None, last_safety=None, nav=SimpleNamespace(mode=SimpleNamespace(value="idle"), goal=None), scan_count=0, backend=m.backend,
                           color=m.color, cleared_voxels=0, grid=m.grid)
    s = LiveView._status(SimpleNamespace(core=core, table=SimpleNamespace(backlog=0), errors=0, ended=False), 1.0)
    assert s["no_go"][0]["name"] == "glass" and np.shape(s["no_go"][0]["points"]) == (2, 3)
    assert abs(s["no_go"][0]["points"][0][2] - m.ground()) < 0.3 and "no_go_waiting" not in s
    m.new_session()
    m.packet = run[1][30]
    s = LiveView._status(SimpleNamespace(core=core, table=SimpleNamespace(backlog=0), errors=0, ended=False), 1.0)
    assert "no_go" not in s and s["no_go_waiting"] == ["glass"]
