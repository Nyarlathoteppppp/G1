"""Hidden by a person during the check; doubtful things after LOOKING; second thing of the same kind within the radius of a ruled-out one."""
import numpy as np

from realtime.runtime.search import SearchState
from realtime.semantic_memory.objects import Located
from realtime.simulation.detector import SimDetector, word_vector
from realtime.tests.conftest import run  # noqa: F401
from realtime.tests.test_search import CUP, Task, at, found
from realtime.vision.open_vocabulary import EMBED, Detections


def show(k, title):
    print(f"\n--- {title}: {k.s.state.value}; things {[(int(i), p.round(2).tolist()) for i, p in zip(k.m.things.id, k.m.things.position)]}, refused {k.m.things.refused}")
    for row in k.s.log:
        print("   ", row)


def test_person_in_front(run):
    for gap in (0.4, 0.8):
        k = Task(run, [("cup", CUP, 6)])
        k.go(1.0)
        g = k.m.planner.goal.position
        k.go(1.0, "arrived")
        d = (g - np.array(CUP[:2])) / np.linalg.norm(g - np.array(CUP[:2]))
        person = (CUP[0] + gap * d[0], CUP[1] + gap * d[1], 0.0)
        k.go(2.0, "arrived", [("person", person)])
        show(k, f"a person stands {gap} m in front of the cup for 2 s (4 pictures)")


def test_doubtful(run):
    k = Task(run, [("cup", (9.0, 4.9, 0.0), 4)])                                  # in a part of the building that is not mapped yet
    v = 0.485 * word_vector("cup") + np.sqrt(1 - 0.485 ** 2) * word_vector("vase")
    v = (v / np.linalg.norm(v)).astype(np.float32)
    for n in range(3):
        k.m.things.add(k.t - 5 + n, Detections(np.zeros((1, 4)), np.full(1, 0.5), v[None], np.full(1, SimDetector.shift), np.full(1, SimDetector.scale)), [at(*CUP)], 0)
    print("\nscores", k.m.things.scores(word_vector("cup")).round(2).tolist())
    k.go(1.0)
    k.go(0.5, "arrived")
    show(k, "arrived at the place from which the right thing (score 0.64) can be seen better; frontiers are still open")


def test_two_of_a_kind(run):
    """Two cups 0.55 m apart (own entries). The wrong one is refused, the right one next to it is excluded with it."""
    k = Task(run, [])
    mine = word_vector("my cup")
    k.m.semantics.texts["cup"] = word_vector("cup")
    for n in range(4):
        k.m.things.add(k.t - 5 + n, found("cup", "cup"), [at(*CUP), at(CUP[0] + 0.55, CUP[1], CUP[2])], 0)
    print("\nthings", k.m.things.position.round(2).tolist())
    k.go(1.0)
    first = k.s.target.index
    k.go(1.0, "arrived")
    k.go(3.0, "arrived", [("vase", tuple(k.s.target.position))])
    show(k, f"first target {first} is not it")
    print("    candidates left", k.s._candidates(0.12, True))
