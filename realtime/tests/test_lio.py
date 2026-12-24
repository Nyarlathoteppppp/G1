"""Odometry in scenes where LiDAR sees too little, or the wrong thing. Synthetic walks, see simulation/synthetic.py."""
from dataclasses import replace
from functools import lru_cache

import numpy as np
import pytest

from realtime import _core
from realtime.benchmarks.degeneracy import corridor
from realtime.config import g1
from realtime.geometry import inv
from realtime.localization.leg_odometry import LegConfig
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World


@lru_cache(maxsize=4)
def recording(scene: str, seconds: float = 20.0, speed: float = 0.8, turn_rate: float = 0.0):
    if scene == "room":
        w = World(name="room").floor(-6, -5, 6, 5).wall(-5, -4, 5, -4).wall(-5, 4, 5, 4).wall(-5, -4, -5, 4).wall(5, -4, 5, 4).box(2, 1, 0, 2.8, 2, 1.2)
    elif scene == "end":                                   # blank corridor that ends in a wall
        w = corridor("blank")
        w.wall(16.0, -1.3, 16.0, 1.3)
    else:
        w = corridor(scene)
    return walk(w, seconds, speed=speed, seed=1, turn_rate=turn_rate)


def track(run, legs=True, leg_error=(0.0, 0.0, 0.0), **settings) -> dict:
    """Runs the odometry over a recording. Position errors are along the axes of the world, from levelling on."""
    cfg = g1.core_config().lio
    for k, v in settings.items():
        assert hasattr(cfg, k)
        setattr(cfg, k, v)
    lio, rng = _core.Lio(cfg), np.random.default_rng(3)
    start, k, rows, results, first = None, 0, [], [], run.scans[0].t_end
    for scan, T in zip(run.scans, run.truth):
        j = np.searchsorted(run.imu[:, 0], scan.t_end + 0.006)
        lio.add_imu_batch(run.imu[k:j])
        k = j
        if legs:
            i = min(len(run.velocity) - 1, np.searchsorted(run.velocity[:, 0], scan.t_end))
            v = run.velocity[max(0, i - 10):i + 1, 1:].mean(0) * 1.03 + rng.normal(0, 0.05, 3)
            if scan.t_end - first > 3.0:
                v = v + np.asarray(g1.T_BODY_IMU)[:3, :3].T @ np.asarray(leg_error)
            lio.add_velocity(scan.t_end, v, LegConfig().sigma + LegConfig().sigma_scale * float(np.linalg.norm(v)))
        r = lio.process(scan.t0, scan.t_end, scan.xyz, scan.rel_time)
        if r.just_levelled:
            start = T @ inv(np.asarray(r.T_world_imu))
        if start is not None:
            rows.append([r.t, *(start @ np.asarray(r.T_world_imu))[:3, 3] - T[:3, 3], r.position_sigma, r.disputed, r.conflict, r.ignored_directions > 0, r.profiles, r.profiles_used])
            results.append(r)
    a = np.array(rows, float)
    return {"t": a[:, 0], "error": a[:, 1:4], "sigma": a[:, 4], "disputed": a[:, 5] > 0, "conflict": a[:, 6] > 0, "ignored": a[:, 7] > 0, "profiles": a[:, 8].sum(), "used": a[:, 9].sum(), "results": results}


def test_niches_that_no_normal_shows_still_tell_the_position():
    r, without = (track(recording("niche", 30.0), legs=False, profile_step=v) for v in (0.075, 0.0))
    assert r["ignored"].mean() < 0.02 and without["ignored"].mean() > 0.3 and not r["disputed"].any()
    assert np.abs(r["error"]).max() < 0.30 and r["sigma"].max() < 0.05 < 1.0 < without["sigma"].max()


@pytest.mark.parametrize("scene", ["blank", "hall"])
def test_the_profile_test_finds_nothing_where_there_is_nothing(scene):
    r = track(recording(scene), legs=False)
    assert r["used"] <= 0.02 * max(50, r["profiles"]) and r["ignored"].mean() > 0.9
    without = track(recording(scene), legs=False, profile_step=0.0)
    assert np.abs(r["error"]).max() < 1.3 * np.abs(without["error"]).max() + 0.05


def test_one_person_who_walks_along_does_not_hold_the_robot_back():
    r = track(recording("follow"))
    assert np.abs(r["error"][:, 0]).max() < 1.0 and r["disputed"].mean() > 0.5 and not r["conflict"].any()
    fooled = track(recording("follow"), dispute_speed=0.0)
    assert np.abs(fooled["error"][-1, 0]) > 8.0 and fooled["sigma"][-1] < 0.05  # what happens without the witness: lost, and sure of it


def test_a_group_that_walks_along_is_reported_as_a_conflict():
    r = track(recording("crowd"))
    first = int(np.argmax(r["conflict"]))
    assert r["conflict"].any() and np.abs(r["error"][first, 0]) < 0.75
    assert r["conflict"][first:].mean() > 0.9 and np.all(3 * r["sigma"][first:] > np.abs(r["error"][first:, 0]))   # it stays lost, and says how much


def test_legs_that_step_on_the_spot_do_not_move_a_robot_that_sees_a_room():
    r = track(recording("room", 12.0, 0.0), leg_error=(0.5, 0.0, 0.0))
    assert np.abs(r["error"]).max() < 0.05 and r["conflict"].any()
    first = r["t"][int(np.argmax(r["conflict"]))] - r["t"][0]
    assert first < 7.0
    assert not track(recording("room", 12.0, 0.0))["disputed"].any()


def test_the_wall_at_the_end_of_a_corridor_is_believed():
    """A true constraint with the narrowest support there is, and legs that are 3 % wrong."""
    r = track(recording("end"))
    assert not r["disputed"].any()
    seen = ~r["ignored"]
    assert seen.mean() > 0.5 and np.abs(np.diff(r["error"][seen][-40:, 0])).max() < 0.03


def test_a_robot_that_stands_still_stays_where_it_is():
    r = track(recording("blank", 12.0, 0.0), legs=False)
    assert np.abs(r["error"]).max() < 0.05 and not r["disputed"].any()


def with_hole(run, start: float, length: float, what: str = "both"):
    """The recording with nothing between `start` and `start + length` seconds after its first scan. `link`: without what would
    have arrived meanwhile, so that the first scan afterwards began without IMU data."""
    a = run.scans[0].t0 + start
    keep = [not (what != "imu" and s.t_end > a and (s.t_end if what == "link" else s.t0) < a + length) for s in run.scans]
    imu = run.imu if what == "scan" else run.imu[(run.imu[:, 0] < a) | (run.imu[:, 0] > a + length)]
    return replace(run, scans=[s for s, k in zip(run.scans, keep) if k], truth=[T for T, k in zip(run.truth, keep) if k], imu=imu)


@pytest.mark.parametrize("what", ["both", "imu", "scan"])
@pytest.mark.parametrize("length", [0.3, 1.0])
def test_sensors_that_drop_out_for_a_moment_do_not_lose_the_robot(what, length):
    for start in (6.0, 6.25, 6.5, 6.75):              # other phases of the gait
        r = track(with_hole(recording("room", 12.0, 0.5), start, length, what), legs=False)
        assert np.abs(r["error"][-10:]).max() < 0.05, (start, np.abs(r["error"][-10:]).max())


def test_a_scan_that_began_in_the_hole_does_not_lose_the_robot():
    """Its shape is unknown, so it must not settle the pose before the next one is searched with. The robot starts to turn meanwhile."""
    for start in (2.07, 2.47):
        r = track(with_hole(recording("room", 9.0, 0.5, 1.0), start, 1.6, "link"), legs=False)
        assert np.abs(r["error"][-10:]).max() < 0.05, (start, np.abs(r["error"][-10:]).max())


def test_many_short_holes_in_a_row_leave_as_much_doubt_as_a_long_one():
    """Without IMU data and with a scan lost, the scans after it are not used. The search with the first good one looks as far as the
    robot may have turned since the last one that was, not as if it had made up its mind anew every 0.1 s."""
    run = with_hole(recording("room", 9.0, 0.5), 3.0, 1.9, "imu")
    lost = next(i for i, s in enumerate(run.scans) if s.t0 >= run.scans[0].t0 + 3.0)
    r = track(replace(run, scans=run.scans[:lost] + run.scans[lost + 1:], truth=run.truth[:lost] + run.truth[lost + 1:]), legs=False)
    unused = [x for x in r["results"] if not x.ok]
    last = max(x.t for x in r["results"] if x.ok and x.t < unused[0].t)
    turned = [np.sqrt((R @ np.asarray(x.pose_cov)[:3, :3] @ R.T)[2, 2]) for x in unused for R in [np.asarray(x.T_world_imu)[:3, :3]]]
    assert len(unused) > 14 and all(s > 0.05 + 0.3 * (x.t - last - 0.1) for x, s in zip(unused, turned)), np.round(turned, 2)
    assert np.abs(r["error"][-10:]).max() < 0.05


def test_the_first_imu_data_after_a_hole_do_not_look_like_a_fall():
    """Until the next scan the pose comes from the IMU alone, and one sample speaks for its own moment, not for the whole hole."""
    run, tilt = recording("room", 12.0, 0.5), []
    for start in np.arange(6.0, 6.6, 0.1):             # phases of the gait
        lio, a = _core.Lio(g1.core_config().lio), run.scans[0].t0 + start
        lio.add_imu_batch(run.imu[run.imu[:, 0] < a])
        for s in run.scans:
            if s.t_end < a - 0.01:
                lio.process(s.t0, s.t_end, s.xyz, s.rel_time)
        lio.add_imu_batch(run.imu[(run.imu[:, 0] > a + 0.8) & (run.imu[:, 0] < a + 0.83)])
        T = np.asarray(lio.state_at(a + 0.83)[0]) @ inv(np.asarray(g1.T_BODY_IMU))
        tilt.append(np.arccos(T[2, 2]))
    assert max(tilt) < 0.06, np.round(tilt, 3)


def test_without_the_bridge_a_hole_does_lose_it():
    """Keeps the tests above honest: the same holes with the last IMU sample held and no search."""
    worst = [np.abs(track(with_hole(recording("room", 12.0, 0.5), s, 1.0), legs=False, max_imu_hold=99.0, search_after=99.0)["error"][-10:]).max() for s in (6.0, 6.25, 6.5, 6.75)]
    assert max(worst) > 0.2


def test_scans_without_imu_data_are_not_put_into_the_map():
    r = track(with_hole(recording("room", 12.0, 0.5), 6.0, 1.0, "imu"), legs=False)["results"]
    assert 8 <= sum(x.distorted for x in r) <= 11
    assert not any(x.distorted for x in track(recording("room", 12.0, 0.5), legs=False)["results"])
