"""How long the steps of saving take, for a map of the size given (points of the coloured map are made up, structure as in the program)."""
import sys, time, tempfile, shutil
from pathlib import Path
import numpy as np
from realtime import _core
from realtime.config import g1
from realtime.mapping.backend import MapBackend, Keyframe
from realtime.mapping.global_grid import GlobalGrid
from realtime.semantic_memory.objects import ObjectMap
from realtime.runtime import stored
cfg = g1.core_config()
rng = np.random.default_rng(0)
for voxels, frames in ((300_000, 100), (1_000_000, 300)):
    color = _core.ColorMap(cfg.color)
    side = int(np.sqrt(voxels / 3))
    x = rng.uniform(-30, 30, (voxels, 3)).astype(np.float32); x[:, 2] = np.round(rng.uniform(0, 3, voxels), 2)
    e = color.extract(); print({k: (v.dtype, v.shape) for k, v in e.items()} if voxels == 300_000 else "", flush=True)
    n = voxels
    color.load(x, rng.integers(0, 255, (n, 3), np.uint8), rng.random(n).astype(e["info"].dtype) if e["info"].ndim == 1 else rng.random((n,) + e["info"].shape[1:]).astype(e["info"].dtype),
               rng.integers(1, 200, (n,) + e["hits"].shape[1:]).astype(e["hits"].dtype), rng.integers(0, 9, (n,) + e["views"].shape[1:]).astype(e["views"].dtype), rng.integers(0, frames, n).astype(e["owner"].dtype))
    b = MapBackend(cfg.backend)
    for i in range(frames):
        b.keyframes.append(Keyframe(i, float(i), np.eye(4), np.eye(4), rng.integers(-3000, 3000, (4000, 3)).astype(np.int16), float(i), 0))
    d = Path(tempfile.mkdtemp(dir="/tmp/claude-0/s/952302915169/scratchpad/review/motion"))
    marks = []
    old = Path.replace
    def rep(self, target): marks.append((time.perf_counter(), Path(target).name)); return old(self, target)
    Path.replace = rep
    t0 = time.perf_counter(); w = stored.map_writer(d, color, b, GlobalGrid(), ObjectMap(), "f"); t1 = time.perf_counter(); w(); t2 = time.perf_counter()
    Path.replace = old
    print(f"voxels {len(color)} keyframes {frames}: copy {t1 - t0:.2f} s, write {t2 - t1:.2f} s;", [(n, round(t - t1, 2)) for t, n in marks], flush=True)
    shutil.rmtree(d)
