"""Same visible() hits, two accumulation rules: repository best-gap + witness, versus one-pass weighted running mean with online gain."""
import shutil, time
import numpy as np
import scene
from scene import *
_t = scene.texture
def texture(p, f, cell=None, seed=5): return _t(p, f, .40, seed)
scene.texture = texture
from sitefusion.paint import visible, paint
xyz, face, col = surface_points(.03, .008); N = 30
c, R = path(N); D, I, _ = zip(*[render(a, b) for a, b in zip(c, R)]); D = np.stack(D)
rng = np.random.default_rng(1); root = "/tmp/claude-0/s/952302915169/scratchpad/audit-fusion-nav/alt_tmp"
def lin(x): x = x / 255.; return np.where(x <= .04045, x / 12.92, ((x + .055) / 1.055) ** 2.4)
def enc(l): l = np.clip(l, 0, 1); return 255 * np.where(l <= .0031308, l * 12.92, 1.055 * l ** (1 / 2.4) - .055)
def case(name, ev, dc=0):
    shutil.rmtree(root, ignore_errors=True)
    ds = Fake(root, xyz, c + dc, R, D, [expose(a, e) for a, e in zip(I, ev)])
    # repository rule + why candidates fail the second pass
    n = len(xyz); best = np.full(n, np.inf); src = np.zeros(n, int); rgb0 = np.zeros((n, 3)); hits = []
    for f in range(1, N + 1):
        idx, uv, gap, rgb = visible(ds, f); hits.append((idx, gap, rgb)); p = gap < best[idx]; j = idx[p]; best[j] = gap[p]; src[j] = f; rgb0[j] = rgb[p]
    other = np.zeros(n, int); agree = np.zeros(n, int)
    for f, (idx, gap, rgb) in enumerate(hits, 1):
        far = np.abs(src[idx] - f) >= 2; other[idx[far]] += 1; agree[idx[far & (np.abs(rgb0[idx] - rgb.astype(int)).max(1) <= 36)]] += 1
    cand = src > 0; kept = agree > 0
    # one pass: weight = cos(view)/z^2 proxied by 1/z^2 and gap; online exposure gain from overlap
    out = {}
    for tag, comp in (("mean", False), ("mean+gain", True)):
        S = np.zeros((n, 3)); Wt = np.zeros(n); g = np.zeros(N)
        for f, (idx, gap, rgb) in enumerate(hits):
            z = np.linalg.norm(xyz[idx] - ds.centres[f], axis=1); w = 1 / z**2 / (1 + (gap / .02) ** 2); L = lin(rgb.astype(float))
            if comp and f:
                old = Wt[idx] > 0; lum = L.mean(1); ref = S[idx].mean(1) / np.maximum(Wt[idx], 1e-9); ok = old & (lum > .02) & (lum < .85) & (ref > .02)
                if ok.sum() > 50: g[f] = np.median(np.log(ref[ok] / lum[ok])); L = L * np.exp(g[f])
            np.add.at(S, idx, L * w[:, None]); np.add.at(Wt, idx, w)
        out[tag] = enc(S / np.maximum(Wt, 1e-9)[:, None])
    def score(rgb, m, ref):
        e = np.abs(rgb[m] - ref[m]).max(1); nn = cKDTree(xyz[m]).query(xyz[m], k=2)[1][:, 1]; same = np.abs(ref[m] - ref[m][nn]).max(1) < 3
        return f"median |err| {np.median(e):5.1f}, >36: {np.mean(e > 36):5.1%}, speckle between same-colour neighbours {np.median(np.abs(rgb[m] - rgb[m][nn]).max(1)[same]):.1f}"
    ref = enc(lin(col) * 2.0 ** ev[0])     # gauge: exposure of the first frame
    print(f"{name}: candidates {cand.sum()}, kept {kept.sum()} ({kept.sum()/cand.sum():.1%}); rejected because no other view {np.sum(cand & (other == 0))/np.sum(cand & ~kept):.0%}, colour mismatch {np.sum(cand & ~kept & (other > 0))/np.sum(cand & ~kept):.0%}")
    print("   best-gap (repository)      ", score(rgb0, kept, ref)); print("   weighted running mean      ", score(out["mean"], kept, ref)); print("   weighted mean + online gain", score(out["mean+gain"], kept, ref), flush=True)
case("ideal", np.zeros(N)); case("exposure +-1 EV independent", rng.uniform(-1, 1, N)); case("exposure slow drift -1..+1", np.linspace(-1, 1, N)); case("5 cm map offset", np.zeros(N), np.array([.05, .05, 0]) / np.sqrt(2))
