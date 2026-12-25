"""Object map: joining a stored map, identical neighbours, misses of things that were reported without a place, limit of the query."""
import numpy as np

from realtime.geometry import make
from realtime.semantic_memory.depth import PatchDepth
from realtime.semantic_memory.objects import Located, ObjectMap, locate
from realtime.simulation.detector import SimDetector, word_vector
from realtime.vision.open_vocabulary import EMBED, Detections

K = np.array([[160.0, 0, 159.5], [0, 160.0, 119.5], [0, 0, 1]])
R = np.array([[0.0, 0, 1], [-1, 0, 0], [0, -1, 0]])


def found(*names, rng=None, spread=0.0, own=None):
    n = len(names)
    v = np.array([word_vector(k) for k in names]).reshape(n, EMBED)
    if own is not None:
        v = v + own
    if rng is not None:
        v = v + spread * rng.normal(size=v.shape) / np.sqrt(EMBED)
    v = v / np.linalg.norm(v, axis=1, keepdims=True)
    return Detections(np.zeros((n, 4)), np.full(n, 0.5), v.astype(np.float32), np.full(n, SimDetector.shift), np.full(n, SimDetector.scale))


def at(x, y, z=0.0, size=0.5, distance=2.0):
    return Located(np.array([x, y, z], float), size, distance)


print("=== 1. join: two chairs 0.65 m apart, always seen together in one picture, stored and joined into the running map")
m = ObjectMap()
for k in range(10):
    m.add(float(k), found("chair", "chair"), [at(2.0, 0.0), at(2.0, 0.65)], 0)
print("before:", len(m), "things", m.position.round(2).tolist(), "views", m.views.tolist())
i = int(m.id[0])
m.refused.add((i, "my chair"))
new = ObjectMap()                       # the map of the new session, empty when the stored map is recognised
new.join(m, 0)
print("after join into an empty map:", len(new), "things", new.position.round(2).tolist(), "views", new.views.tolist(), "refused", new.refused)

print("=== 1b. the same with the noise of the simulated detector (spread 0.35), 200 trials, distance -> share of pairs that become one")
rng = np.random.default_rng(0)
for d in (0.5, 0.6, 0.65, 0.7, 0.75, 0.8):
    n = kept = 0
    for _ in range(200):
        a = ObjectMap()
        for k in range(8):
            a.add(float(k), found("chair", "chair", rng=rng, spread=0.35), [at(2.0, 0.0), at(2.0, d)], 0)
        if len(a) == 2:
            kept += 1
            b = ObjectMap()
            b.join(a, 0)
            n += len(b) == 1
    print(f"   {d:.2f} m: {kept} of 200 pairs kept apart in the first map, {n} of them become one in the join")

print("=== 2. identical neighbours: positions after 40 pictures, robot sees both, position noise 3 cm")
for d in (0.5, 0.65, 0.8, 0.9):
    a = ObjectMap()
    order = []
    for k in range(40):
        ids = a.add(float(k), found("chair", "chair", rng=rng, spread=0.35), [at(2.0 + rng.normal(0, .03), 0.0 + rng.normal(0, .03), distance=3.0), at(2.0 + rng.normal(0, .03), d + rng.normal(0, .03), distance=3.0)], 0)
        order.append(ids.tolist())
    swaps = sum(o != order[0] for o in order)
    print(f"   {d:.2f} m apart: {len(a)} things at y = {a.position[:, 1].round(2).tolist()} (true 0.00 and {d:.2f}), the assignment differs from the first picture in {swaps} of 40 pictures, views {a.views.tolist()}")

print("=== 2b. with a lasting difference in appearance (two different chairs, cosine about 0.9)")
own = np.stack([rng.normal(size=EMBED), rng.normal(size=EMBED)]) * 0.33 / np.sqrt(EMBED)
for d in (0.5, 0.65, 0.8):
    a = ObjectMap()
    for k in range(40):
        a.add(float(k), found("chair", "chair", rng=rng, spread=0.35, own=own), [at(2.0, 0.0 + rng.normal(0, .03), distance=3.0), at(2.0, d + rng.normal(0, .03), distance=3.0)], 0)
    print(f"   {d:.2f} m apart: {len(a)} things at y = {a.position[:, 1].round(2).tolist()}")

print("=== 3. note_missing: the thing is reported by the detector in every picture, but its patch has the depth of the wall")
a = ObjectMap()
for k in range(2):
    ids = a.add(float(k), found("cup"), [at(3.0, 0.0, 0.0, size=0.08, distance=6.0)], 0)
print("missing before:", a.missing.tolist())
depth = np.full((15, 20), 5.0)
d = PatchDepth(depth=depth, points=np.dstack([depth, 0 * depth, 0 * depth]), count=0 * depth + 9, spread=0 * depth, valid=np.isfinite(depth))
for k in range(3):
    # reported, but no place (None) - or a place on the wall 2 m behind
    ids = a.add(10.0 + k, found("cup"), [None], 0)
    a.note_missing(ids, d, 16, K, make(R))
    print("  picture", k, "ids of the answer", ids.tolist(), "misses", a.misses.tolist(), "missing", a.missing.tolist())
print("candidates in the first pass:", a.query(word_vector("cup"), 0.25, 2, 12, (), missing=False), "| last chance:", len(a.query(word_vector("cup"), 0.25, 1, 12, (), missing=True)))
