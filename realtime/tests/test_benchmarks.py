"""The numbers of the benchmarks mean what BENCHMARKS.md says they mean."""
import numpy as np
import pytest


def test_a_failed_run_counts_as_the_longest_one():
    """Otherwise a usage of the model that gives up in the difficult cases would look faster."""
    from realtime.benchmarks.model_delay import summary

    def row(seed, **changes):
        r = dict(scene="crossing", usage="hold", model="oracle", delay=0.2, lookahead=1.0, seed=seed, success=True, mode="arrived", time_s=20.0, path_m=5.0, goal_distance_m=0.2,
                 collisions=[], fallen=False, min_clearance_m=0.5, min_pedestrian_gap_m=0.4, turn_rms=0.2, off_route_mean_m=0.05, gate_cut=0.0, usable=None)
        return r | changes
    into, by = ({"t": 9.0, "until": 9.5, "what": "walker_1", "approach": v, "speed": 0.4} for v in (0.3, -0.2))
    s, = summary([row(0), row(1, time_s=30.0, success=False, collisions=[into]), row(2, time_s=14.0, success=False, mode="goto", fallen=True, collisions=[by, by]),
                  row(3, time_s=120.0, success=False, mode="waiting", goal_distance_m=3.0)], longest=120.0)
    assert (s["runs"], s["arrived"], s["reached_goal"], s["fallen"], s["out_of_time"]) == (4, 1, 2, 1, 1)
    assert s["time_s_p50"] == 20.0 and s["time_s_p50_all"] == 120.0            # 20, 120, 120, 120
    assert (s["contact_runs"], s["robot_walked_into"], s["walked_into_robot"]) == (2, 1, 2)


@pytest.mark.parametrize("lookalike", [False, True])
def test_the_lookalike_deceives_the_simulated_detector_at_any_distance(lookalike):
    from types import SimpleNamespace

    from realtime.benchmarks.find_object import make_detector
    from realtime.simulation.world import World

    w = World(name="room", goal=(0, 0, None)).floor(-2, -3, 6, 3).box(1.5, -0.2, 0, 1.9, 0.2, 1.4, label="carton")
    eyes = make_detector({"latency": 0.1, "detector": "sim", "miss": 0.0, "lookalike": lookalike}, 0)
    pose = SimpleNamespace(at=lambda t: (np.eye(3)[None], np.array([[0.0, 0.0, 1.0]])))
    T = np.eye(4)
    T[:3, :3] = [[0, 0, 1], [-1, 0, 0], [0, -1, 0]]
    eyes.attach(SimpleNamespace(world=w, scene=w.scene()[0], history=pose, walker_ids=[], robot=SimpleNamespace(t=0.0), fault=lambda kind: None,
                                camera=SimpleNamespace(truth=SimpleNamespace(T_imu_cam=T))))
    assert eyes.submit(np.full((480, 640, 3), 90, np.uint8), 0.0, ["extinguisher"])
    _, found, texts = eyes._ready
    score = found.scores(texts["extinguisher"])[0, 0]
    assert score > 0.25 if lookalike else score < 0.12


# ---- encounters in the plane --------------------------------------------------------------------------
def test_people_of_the_conflict_scene_really_come_across():
    """They would meet a robot that walks on as it does, and nobody appears close to it."""
    from realtime.benchmarks.encounters import Meeter

    rng, met, seen = np.random.default_rng(0), [], []
    for _ in range(40):
        m, near = Meeter(rng, 1.0), np.inf
        for n in range(350):
            robot = np.array([0.45 * 0.02 * n, 0.0])
            m.advance(0.02, 0.02 * n, robot)
            if m.times:
                if np.isinf(near):
                    seen.append(np.linalg.norm(m.position() - robot))
                near = min(near, np.linalg.norm(m.position() - robot))
        met.append(near)
    assert max(met) < 0.35 and min(seen) > 2.95


def test_people_of_the_return_scene_come_back_along_their_way():
    from realtime.benchmarks.encounters import Returner

    rng, turned = np.random.default_rng(0), []
    for _ in range(40):
        m, passed, back, near, robot = Returner(rng, 0.0), None, None, np.inf, np.zeros(2)
        for n in range(590):
            m.advance(0.02, 0.02 * n, robot)
            way = m.v if n == 0 else way
            if passed is None and m.p @ way > 0:
                passed = 0.02 * n
            if back is None and m.v @ way < 0:
                back, near = 0.02 * n, np.inf
                turned.append(back - passed)
            near = min(near, np.linalg.norm(m.p))
        assert m.times == 1 and near < 0.35                                # the second time as close as the first
        assert m.v == pytest.approx(-way)
    assert min(turned) > 1.25 and max(turned) < 3.55 and np.std(turned) > 0.4        # nobody turns round at once


def test_somebody_who_stops_is_an_obstacle_and_not_an_eternal_threat(monkeypatch):
    """The bench once went on reporting the speed of people who had stopped, and never as standing. The robot waited for them until the end."""
    from types import SimpleNamespace

    from realtime.benchmarks import encounters as E

    who = SimpleNamespace(radius=0.22, p=np.array([3.0, -3.0]))
    who.position = lambda: who.p
    who.advance = lambda dt, now, robot: setattr(who, "p", np.array([3.0, np.clip(now - 9.0, -3.0, 0.0)]))
    monkeypatch.setattr(E, "scenario", lambda name, seed: (E.Hall((-2.0, -4.0, 8.0, 4.0), []), [who], (0.0, 0.0, 0.0), (6.0, 0.0)))
    r = E.run("stops", 0, max_time=45.0)
    assert r["mode"] == "arrived" and not r["contacts"]


def test_contacts_before_the_release_are_not_blamed_on_the_planner():
    from realtime.benchmarks.encounters import summary

    row = dict(mode="arrived", time_s=20.0, path_m=8.0)
    early, late = ({"t": 5.0, "until": 5.2, "who": 0, "approach": v, "allowed": a} for v, a in ((0.0, False), (0.3, True)))
    s = summary([row | {"contacts": [early]}, row | {"contacts": [early, late]}, row | {"contacts": []}])
    assert (s["contact_runs"], s["contacts"], s["robot_walked_into"], s["before_it_could_move"]) == (1, 1, 1, 2)


@pytest.mark.parametrize("seed", [0, 1])
def test_keeps_clear_of_people_who_come_across_and_never_give_way(seed):
    from realtime.benchmarks.encounters import run

    r = run("conflict", seed, max_time=42.0)
    assert len(r["meetings"]) >= 4 and min(r["meetings"]) > 0.05 and r["path_m"] > 9.0
