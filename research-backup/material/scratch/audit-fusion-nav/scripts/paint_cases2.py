"""Run the repository's paint() on synthetic data with controlled errors. Truth colour known for every point."""
import sys, time, tempfile, shutil, io, contextlib
import numpy as np
from scipy.ndimage import gaussian_filter
from scene import *
from sitefusion.paint import paint
import scene
CELL = float(sys.argv[1])
_t = scene.texture
def texture(p, f, cell=None, seed=5): return _t(p, f, CELL, seed)
scene.texture = texture
xyz, face, col = surface_points(.03, .008)
N = 30
c, R = path(N)
D, I, _ = zip(*[render(a, b) for a, b in zip(c, R)])
D = np.stack(D)
seen = np.zeros(len(xyz), bool)
for i in range(N):
    p = (xyz - c[i]) @ R[i]; z = p[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"): uv = p[:, :2] / z[:, None] * F + [W/2, H/2]
    ins = (z > .6) & (uv[:, 0] >= 2) & (uv[:, 0] < W-2) & (uv[:, 1] >= 2) & (uv[:, 1] < H-2) & (np.linalg.norm(xyz - c[i], axis=1) < 7.5)
    r = np.flatnonzero(ins); d = xyz[r] - c[i]; t, _ = cast(c[i], d); seen[r[t > 1 - .04 / np.linalg.norm(d, axis=1)]] = True
print(f"points {len(xyz)}, truly visible from >=1 frame {seen.sum()}", flush=True)
rng = np.random.default_rng(1)
root = "/tmp/claude-0/s/952302915169/scratchpad/audit-fusion-nav/paint_tmp_" + sys.argv[1]
def run(name, depth=D, dc=0, dR=None, ev=None):
    shutil.rmtree(root, ignore_errors=True)
    C = c + dc
    RR = R if dR is None else np.einsum("nij,njk->nik", dR, R)
    im = I if ev is None else [expose(a, e) for a, e in zip(I, ev)]
    ds = Fake(root, xyz, C, RR, depth, im)
    t = time.time()
    m = paint(ds, root + "/out")
    s = np.load(root + "/out/photo_source.npz")
    rows = s["lidar_row"]; rgb = s["rgb"].astype(float)
    truth = col[rows]
    if ev is not None:   # judge against truth under the source frame's own exposure
        g = np.stack([expose(truth[k:k+1], ev[f-1])[0] for k, f in enumerate(s["image_id"])]) if len(rows) < 1 else None
        E = ev[s["image_id"] - 1]
        x = truth / 255; lin = np.where(x <= .04045, x/12.92, ((x+.055)/1.055)**2.4) * 2.0**E[:, None]; lin = np.clip(lin, 0, 1)
        truth = 255*np.where(lin <= .0031308, lin*12.92, 1.055*lin**(1/2.4)-.055)
    wrong = np.abs(rgb - truth).max(1) > 36
    cand = m["candidate_points"]
    nn = cKDTree(xyz[rows]).query(xyz[rows], k=2)[1][:, 1]
    diff = np.mean(s["image_id"] != s["image_id"][nn])
    print(f"{name:46s} cand/visible {cand/seen.sum():6.1%}  kept/visible {len(rows)/seen.sum():6.1%}  kept/cand {len(rows)/cand:6.1%}  wrong colour among kept {wrong.mean():6.1%}  nearest neighbour from another frame {diff:5.1%}  median reported gap {100*np.median(s['gap_m']):.2f} cm  ({time.time()-t:.0f}s)", flush=True)
def rotv(deg, axis): return np.stack([Rotation.from_rotvec(np.deg2rad(a) * np.asarray(axis, float)).as_matrix() for a in deg])
run("perfect pose, depth, exposure")
for s in (.01, .02, .04):
    b = 1 + rng.normal(0, s, N)[:, None, None]
    n = np.stack([gaussian_filter(rng.normal(0, 1, (H, W)), 12) for _ in range(N)]); n *= s / n.std()
    run(f"depth: per-frame scale {s:.0%} + smooth noise {s:.0%}", depth=D * b * (1 + n))
for off in (.05, .10, .20):
    run(f"constant map-frame offset {100*off:.0f} cm (x,y)", dc=np.array([off, off, 0]) / np.sqrt(2))
run("constant yaw error 1 deg", dR=rotv(np.full(N, 1.0), [0, 0, 1]))
j = rng.normal(0, .03, (N, 3)); run("independent per-frame jitter 3 cm, 0.5 deg", dc=j, dR=rotv(rng.normal(0, .5, N), [0, 0, 1]))
for a in (.5, 1.0):
    run(f"exposure: independent per-frame uniform +-{a} EV", ev=rng.uniform(-a, a, N))
run("exposure: slow drift -1..+1 EV over the clip", ev=np.linspace(-1, 1, N))
