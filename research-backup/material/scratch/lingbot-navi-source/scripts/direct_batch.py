"""SYNTHETIC: option B = build ObservationBatch directly from LiDAR XYZ (no unprojection), incremental memory in RAM, no disk."""
import sys, time, json, math, resource, os
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
import numpy as np, torch
from scipy.spatial import cKDTree
from lingbot_navi.spatial_memory.observations import ObservationBatch
from lingbot_navi.spatial_memory.builder import MemoryBuilder
from lingbot_navi.spatial_memory.preparation import prepare_memory
from lingbot_navi.spatial_memory.settings import PreparationSettings
from pathlib import Path
torch.set_num_threads(4)
out = Path(sys.argv[1])
# --- round-trip check of prepare_memory's returned transform
d = np.load(out / 'block0' / 'spatial_mem.npz'); arrays, tf = prepare_memory([out / 'block0' / 'spatial_mem.npz'], ['block0'], 'synthetic', preparation=PreparationSettings())
back = (arrays['memory_xyz'].astype(float) - tf[0][:3, 3]) @ tf[0][:3, :3]
dist, idx = cKDTree(d['positions']).query(back)
print('prepared->local round trip: max error %.2e m, features identical: %s' % (dist.max(), np.array_equal(d['features'][idx], arrays['memory_features'])))
print('yaw applied by prepare_memory: %.2f deg, centre %s' % (math.degrees(math.atan2(tf[0][1, 0], tf[0][0, 0])), np.round(d['positions'][idx].mean(0), 3)))

def rss():
    return int(open('/proc/self/statm').read().split()[1]) * 4096 / 1e9
r0 = rss(); t = time.perf_counter()
b = MemoryBuilder(voxel_size=.04, feature_dim=2560, max_voxels=500000, preferred_min_depth=2., preferred_max_depth=5., generator=torch.Generator().manual_seed(0))
print('MemoryBuilder(max_voxels=500000): construct %.2f s, RSS %.2f -> %.2f GB' % (time.perf_counter() - t, r0, rss()))
rng = np.random.default_rng(0)
ts = []
for i in range(40):                                                 # 40 frames x 300 patches, spread so most voxels are new
    n = 300; xyz = torch.from_numpy(rng.uniform([0, 0, 0], [20, 20, 2.8], (n, 3)).astype(np.float32))
    batch = ObservationBatch(features=torch.randn(n, 2560), positions=xyz, rgb=torch.rand(n, 3), depths=torch.from_numpy(rng.uniform(.5, 8, n).astype(np.float32)), before_point_filter=n, after_point_filter=n)
    t = time.perf_counter(); b.add_observation(batch, frame_name=str(i), frame_pose=torch.tensor([0, 0, 1.27, 0, 0, 0, 1.])); ts.append(time.perf_counter() - t)
t = time.perf_counter(); m = b.finalize(); tf_ = time.perf_counter() - t
print('direct ObservationBatch: %.1f ms median per 300-patch frame, %d voxels, finalize %.2f s, RSS %.2f GB' % (1e3 * np.median(ts), len(m.positions), tf_, rss()))

# --- alternative incremental store: dict voxel(0.32) -> row, O(patches) vectorised numpy update, in-RAM model tensors
class Rolling:
    def __init__(s, voxel=.32, cap=30000, dim=2560):
        s.v, s.map, s.n = voxel, {}, 0; s.xyz = np.zeros((cap, 3), np.float32); s.f = np.zeros((cap, dim), np.float32); s.score = np.full(cap, np.inf, np.float32)
    def add(s, xyz, f, depth):
        score = np.abs(depth - 3.5)                                 # prefer 2-5 m like the original two-stream reservoir
        key = np.floor(xyz / s.v).astype(np.int64); order = np.argsort(score)
        for i in order:
            k = tuple(key[i]); j = s.map.get(k)
            if j is None:
                j = s.n; s.map[k] = j; s.n += 1
            elif score[i] >= s.score[j]: continue
            s.xyz[j], s.f[j], s.score[j] = xyz[i], f[i], score[i]
r = Rolling(); ts = []
for i in range(200):
    n = 300; xyz = rng.uniform([0, 0, 0], [20, 20, 2.8], (n, 3)).astype(np.float32); f = rng.standard_normal((n, 2560), np.float32); dd = rng.uniform(.5, 8, n).astype(np.float32)
    t = time.perf_counter(); r.add(xyz, f, dd); ts.append(time.perf_counter() - t)
print('0.32 m in-RAM store: %.2f ms median per frame, %d tokens after 200 frames, %.1f MB' % (1e3 * np.median(ts), r.n, r.n * 2560 * 4 / 1e6))
# --- cost of the release path that is repeated for every predict(): sample memory shipped with the repo
import zipfile
p = '/home/user/robbyant/lingbot-navi/examples/sample_data/memory.npz'
from lingbot_navi.navigation_transformer.api import _load_memory
ck = json.loads(json.load(open(sys.argv[2]))['__metadata__']['lingbotnavi'])
ts = []
for _ in range(3):
    t = time.perf_counter(); mem = _load_memory(p, feature_dim=2560, checkpoint_metadata=ck); ts.append(time.perf_counter() - t)
with np.load(p) as z: meta = json.loads(z['metadata_json'].item()) if 'metadata_json' in z.files else None; files = z.files
print('bundled sample memory.npz: %d points, blocks %s, %.1f MB on disk, _load_memory best of 3: %.2f s; files %s' % (len(mem['memory_xyz']), np.diff(mem['block_cu_seqlens']).tolist(), os.path.getsize(p) / 1e6, min(ts), files))
print('metadata', json.dumps(meta)[:700] if meta else None)
x = mem['memory_xyz'].numpy(); c = mem['block_cu_seqlens'].numpy()
for i in range(len(c) - 1):
    s = x[c[i]:c[i+1]]; print('  block', i, 'extent', np.round(np.ptp(s, 0), 2), 'z range', np.round([s[:, 2].min(), s[:, 2].max()], 2))
f = mem['memory_features'].numpy(); print('feature stats: mean %.4f std %.4f absmax %.2f' % (f.mean(), f.std(), np.abs(f).max()))
