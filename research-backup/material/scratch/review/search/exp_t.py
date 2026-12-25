"""1. An answer without detections and without phrases through the shared-memory slot. 2. CPU time of ObjectMap.join and add against the number of things."""
import os
import time

import numpy as np

from realtime.runtime.channels import SharedLatest
from realtime.semantic_memory.objects import Located, ObjectMap
from realtime.vision.open_vocabulary import COLUMNS, Detections

name = f"review_search_{os.getpid()}"
w = SharedLatest(name, 1 << 16, True)
r = SharedLatest(name, 1 << 16)
try:
    for a in (np.zeros((0, COLUMNS), np.float32), np.zeros((1, COLUMNS), np.float32)):
        w.write(a, id=1)
        h, b = r.read()
        print("written", a.shape, "read", b.shape, b.dtype, "detections", len(Detections.unpack(b)), "after one phrase", len(Detections.unpack(b[1:])))
finally:
    r.close(), w.close()

rng = np.random.default_rng(0)


def filled(n):
    m = ObjectMap()
    for k, (shape, kind) in m.FIELDS.items():
        setattr(m, k, np.zeros((n, *shape), kind))
    m.id[:], m._next = np.arange(1, n + 1), n + 1
    m.position[:] = rng.uniform(-40, 40, (n, 3)) * [1, 1, 0.02]
    m.vector[:] = rng.normal(size=m.vector.shape)
    m.vector /= np.linalg.norm(m.vector, axis=1, keepdims=True)
    m.size[:], m.views[:], m.weight[:] = 0.5, 5, 1.0
    return m


for n in (500, 1000, 2000, 5000):
    old, new = filled(n), filled(20)
    t = time.process_time()
    new.join(old, 10)
    a = time.process_time() - t
    v = rng.normal(size=(32, 512)).astype(np.float32)
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    f = Detections(np.zeros((32, 4)), np.full(32, 0.5), v, np.zeros(32), np.ones(32))
    t = time.process_time()
    new.add(1.0, f, [Located(rng.uniform(-40, 40, 3), 0.5, 2.0) for _ in range(32)], 0)
    print(f"{n} things in the stored map: join {a:.2f} s CPU, one picture with 32 new things {1e3 * (time.process_time() - t):.0f} ms")
