"""Experiments of the review of search.py; nothing is asserted, everything is printed."""
import numpy as np

from realtime.runtime.messages import Report
from realtime.runtime.search import SearchState, Seen
from realtime.semantic_memory.objects import Located, ObjectMap
from realtime.simulation.detector import word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, at, found


def show(k, title):
    print(f"\n--- {title}: state {k.s.state.value}, goal {k.m.planner.goal}, things {[(int(i), p.round(2).tolist()) for i, p in zip(k.m.things.id, k.m.things.position)]}")
    for row in k.s.log:
        print("   ", row)
    print("    ruled out", [(i, p.round(2).tolist(), w) for i, p, w in k.s.ruled_out], "refused", k.m.things.refused)


def test_cancel_while_asking(run):
    """The operator cancels before the vector of the phrase has arrived."""
    k = Task(run, [("cup", CUP, 3)])
    del k.m.semantics.texts["cup"]                 # the detector has not answered yet
    k.go(1.0)
    print("\nstate before cancel", k.s.state.value, "goal", k.m.planner.goal)
    k.m.planner.cancel()                            # what processes.Mapping.command does for "cancel"
    k.go(2.0)
    print("2 s after cancel   ", k.s.state.value, "goal", k.m.planner.goal)
    k.go(6.0)
    show(k, "8 s after cancel, no detector")
    k = Task(run, [("cup", CUP, 3)])
    del k.m.semantics.texts["cup"]
    k.go(1.0)
    k.m.planner.cancel()
    k.m.semantics.texts["cup"] = word_vector("cup")
    k.go(0.5)
    show(k, "cancelled, then the first answer arrives")


def test_no_depth_from_close_by(run):
    """The detector recognises the cup in every picture, but its box holds no LiDAR point (NaN position)."""
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(4.0, "arrived", [("cup", (np.nan, np.nan, np.nan))])
    show(k, "recognised in every picture, but without depth")


def test_detector_stops_after_first_yes(run):
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(0.5, "arrived", [("cup", CUP)])
    show(k, "one picture confirmed it")
    k.go(28.0, "arrived")
    show(k, "then the detector restarts: 28 s without an answer")
    k = Task(run, [("cup", CUP, 3)])
    k.go(1.0), k.go(1.0, "arrived")
    k.go(80.0, "arrived")
    show(k, "no picture at all for 80 s")


def test_stale_copy(run):
    """The thing's position improves by less than `moved` while the robot walks; the check compares with the old copy."""
    for d in (0.45, 0.55, 0.62, 0.68):
        k = Task(run, [("cup", CUP, 3)])
        k.go(1.0)
        old = k.s.target.position.copy()
        now = np.array(CUP) + [d, 0, 0]
        # what the detector sees from now on is `d` beside the first estimate; every picture is also merged into the object map
        ids = []
        end = k.t + 3.0
        while k.t < end:
            ids.append(int(k.m.things.add(k.t, found("cup"), [at(*now, distance=2.0)], 0)[0]))
            k.go(0.5)
        first = k.s.target.position.copy()
        k.go(1.0, "arrived")
        for _ in range(8):
            if k.s.done or k.s.state is not SearchState.CHECKING:
                break
            ids.append(int(k.m.things.add(k.t, found("cup"), [at(*now, distance=2.0)], 0)[0]))
            k.go(0.5, "arrived", [("cup", now)])
        print(f"\nd {d}: ids of the detections {sorted(set(ids))}, target copy {old.round(2)} -> {first.round(2)}")
        show(k, f"offset {d}")
