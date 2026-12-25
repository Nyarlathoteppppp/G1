"""State machine level checks for findings 1, 3, 6, 8, 9 (own scenarios). Everything is printed, nothing asserted."""
import numpy as np

from realtime.runtime.messages import Report
from realtime.runtime.search import SearchConfig, SearchState, Seen
from realtime.simulation.detector import SimDetector, word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, at, found


def show(k, title):
    print(f"\n--- {title}: {k.s.state.value} after {k.t - k.s.started:.1f} s; things {[(int(i), p.round(2).tolist(), int(v)) for i, p, v in zip(k.m.things.id, k.m.things.position, k.m.things.views)]}, refused {k.m.things.refused}")
    for row in k.s.log:
        print("      ", row)


def test_1_recognised_without_depth(run):
    k = Task(run, [("cup", CUP, 6)])
    k.go(1.0), k.go(1.0, "arrived")
    nan = (np.nan,) * 3
    k.go(4.0, "arrived", [("cup", nan), ("sofa", (1.0, 1.0, 0.0))])
    show(k, "1a: every picture recognises the cup, no LiDAR point in its box")
    # The same thing, but the robot looks at something else: nothing says whether the place was in the picture
    k = Task(run, [("cup", CUP, 6)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(4.0, "arrived", [])
    show(k, "1b: empty pictures")


def test_6_detector_dies_or_is_slow(run):
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(0.5, "arrived", [("cup", CUP)])                 # one picture, a yes
    k.go(40.0, "arrived")                                # the detector is restarted: about a minute
    show(k, "6a: first picture confirms, then silence")
    for period in (3.0, 5.0, 7.0, 8.0, 9.0, 12.0):       # a slow detector that always recognises the cup; a picture is exposed when the answer to the one before is in
        k = Task(run, [("cup", CUP, 3)])
        k.go(1.0)
        k.go(0.5, "arrived")
        assert k.s.state is SearchState.CHECKING
        since, exposure, n = k.s._since, k.s._since - 0.1, 0   # the worst case: a picture has just gone off when the robot arrives
        while not k.s.done and k.s.state is SearchState.CHECKING and k.t < since + 120:
            k.t += 0.2
            if k.t >= exposure + period:
                k.m.semantics.seen.append(Seen(exposure, np.array([CUP], float), found("cup")))
                exposure, n = k.t, n + 1
            k.m.report = Report(k.t, k.m.planner.goal.id, "arrived")
            k.m.background(k.t)
        print(f"6b: {period:4.1f} s per picture, all of them show the cup: {k.s.log[-2][1] if not k.s.done else k.s.state.value} ({k.t - since:.0f} s after arrival, {n} answers)")


def test_8_neighbours(run):
    for d in (0.3, 0.45, 0.55, 0.59):
        for size in (0.1, 0.3):
            k = Task(run, [])
            other = (CUP[0], CUP[1] + d, CUP[2])
            for n in range(4):                                # two things that are called alike, always seen together
                k.m.things.add(k.t - 5 + n, found("cup", "cup"), [at(*CUP, size=size), at(*other, size=size)], 0)
            k.go(1.0)
            first = k.s.target.index
            spot = tuple(k.s.target.position)
            right = other if np.linalg.norm(np.array(spot) - CUP) < 0.1 else CUP
            k.go(1.0, "arrived")
            k.go(3.0, "arrived", [("vase", spot), ("cup", right)])      # from close by: the first is a vase, the one next to it is the cup; both are in the picture
            why = [x[1] for x in k.s.log if "ruled" in x[1] or "found" in x[1]]
            print(f"8a: things of {size} m, {d} m apart, first target {first} is a vase, the cup beside it is in the same pictures: {k.s.state.value}; {why}")
    # only the wrong one is in the pictures, the right one is hidden from the standing place
    k = Task(run, [])
    other = (CUP[0], CUP[1] + 0.55, CUP[2])
    for n in range(4):
        k.m.things.add(k.t - 5 + n, found("cup", "cup"), [at(*CUP), at(*other)], 0)
    k.go(1.0), k.go(1.0, "arrived")
    k.go(3.0, "arrived", [("vase", tuple(k.s.target.position))])
    show(k, "8b: the second one is not in the pictures")
    print("       candidates, also in the last chance:", k.s._candidates(0.25), k.s._candidates(0.12, True))
    # hidden for a moment, then seen again
    k = Task(run, [("cup", CUP, 6)])
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(1.0), k.go(1.0, "arrived")
    k.go(3.0, "arrived", [])
    for n in range(8):
        k.m.things.add(k.t, found("cup"), [at(*CUP)], 0)
        k.go(0.5, "explore", [("cup", CUP)])
    k.m.planner.exhausted = True
    for n in range(100):
        if k.s.done:
            break
        k.m.planner.exhausted = True
        k.m.things.add(k.t, found("cup"), [at(*CUP)], 0)
        k.go(0.5, "explore", [("cup", CUP)])
    show(k, "8c: hidden for four pictures, then seen in every picture")


def test_9_refused_and_confirmed(run):
    k = Task(run, [("cup", CUP, 3)])
    k.m.things.refused.add((1, "cup"))
    k.m.planner.open_frontiers, k.s.started = lambda *a: [], -np.inf
    k.go(1.0)
    k.m.planner.exhausted = True
    k.go(1.0)
    k.go(1.0, "arrived")
    k.go(4.0, "arrived", [("cup", CUP)])
    show(k, "9: refused in an earlier task, confirmed in this one")
    k.s = k.m.find("cup", k.t)
    k.go(1.0)
    print("       the next task for the same thing begins with:", k.s.state.value, [x[1] for x in k.s.log])
