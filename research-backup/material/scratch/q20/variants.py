import pickle, sys
from collections import defaultdict
import numpy as np
sys.path.insert(0, "/home/user/G1")
from realtime.simulation.world import SCENES
world = SCENES["office"]()

def outside(p, item):
    q = np.abs(p - np.array(item.center))
    if item.shape == "box":
        return float(np.linalg.norm(np.maximum(q - np.array(item.size) / 2, 0)))
    d = p - np.array(item.center)
    return float(np.hypot(max(0, np.hypot(d[0], d[1]) - item.size[0]), max(0, abs(d[2]) - item.size[1] / 2)))

def patches(r, box, share=.25, gap=.5):
    x0, y0, x1, y1 = box; mx, my = .1*(x1-x0), .1*(y1-y0); d = r["depth"]; rows, cols = d.shape
    u, v = (np.arange(cols)+.5)*16, (np.arange(rows)+.5)*16
    inside = ((v>=y0+my)&(v<=y1-my))[:,None] & ((u>=x0+mx)&(u<=x1-mx))[None,:]
    if not inside.any():
        inside[int(np.clip((y0+y1)/2/16,0,rows-1)), int(np.clip((x0+x1)/2/16,0,cols-1))] = True
    use = inside & r["valid"]
    if not use.any(): return None
    z, p = d[use], r["points"][use]; o = np.argsort(z); z, p = z[o], p[o]
    cuts = np.flatnonzero(np.diff(z) > np.maximum(gap, .1*z[:-1]))+1
    g = np.split(np.arange(len(z)), cuts); g = next((k for k in g if len(k) >= share*len(z)), max(g, key=len))
    return np.median(p[g], 0)

def points(r, box, how, share=.25, sigma=0.0, edge=.1, least=3, gap=.5):
    lo, hi = np.asarray(box[:2], float), np.asarray(box[2:], float); e = edge*(hi-lo); px = r["pixels"]
    m = (sigma*r["K"][0,0]/px[:,2])[:,None]
    k = np.flatnonzero(((px[:,:2] >= lo+e+m) & (px[:,:2] <= hi-e-m)).all(1))
    if len(k) < least: 
        if sigma: return points(r, box, how, share, 0.0, edge, least, gap)
        return None
    k = k[np.argsort(px[k,2])]; z = px[k,2]
    group = np.concatenate([[0], np.cumsum(np.diff(z) > np.maximum(gap, .1*z[:-1]))]); n = group[-1]+1
    if how == "cells":
        side = max(3., float(np.sqrt(np.prod(hi-lo)))/6)
        c = np.floor((px[k,:2]-lo)/side).astype(int) @ [1000,1]
        w = np.array([len(np.unique(c[group==g])) for g in range(n)])/len(np.unique(c))
    elif how == "count":
        w = np.bincount(group)/len(k)
    elif how == "area":
        a = 1/z**2; w = np.bincount(group, a)/a.sum()
    elif how == "center":
        q = np.abs((px[k,:2]-(lo+hi)/2)/((hi-lo)/2)).max(1); a = np.clip(1.2-q, 0, 1); w = np.bincount(group, a)/a.sum()
    elif how == "paint":          # share of the box that the points of a group cover, as squares of one voxel
        S = 24; img = np.zeros((n, S, S), bool); f = r["K"][0,0]
        uv = (px[k,:2]-lo)/(hi-lo)*S; half = (0.02*f/z)[:,None]/(hi-lo)*S
        for (a, b), (da, db), g in zip(uv, np.maximum(half, .5), group):
            img[g, int(max(0, b-db)):int(np.ceil(b+db)), int(max(0, a-da)):int(np.ceil(a+da))] = True
        w = img.mean((1,2)); w = w/max(img.any(0).mean(), 1e-9)
    g = next((g for g, s in enumerate(w) if s >= share), int(np.argmax(w)))
    return np.median(r["seen"][k[group==g]], 0)

SIGMAS = (0.0, 0.03)
V = {"old patches": patches}
for how in ("cells", "count", "area", "center", "paint"):
    for sigma in SIGMAS:
        for share in (.25, .4):
            V[f"{how} s={sigma} {share}"] = lambda r, b, how=how, sigma=sigma, share=share: points(r, b, how, share, sigma)
for name in sys.argv[1:]:
    rows = pickle.load(open(f"/tmp/claude-0/s/952302915169/scratchpad/q20/{name}.pkl", "rb"))
    print(name, len(rows), "poses", sum(len(r["boxes"]) for r in rows), "boxes")
    for v, f in V.items():
        e, none = [], 0
        for r in rows:
            for b, n in zip(r["boxes"], r["names"]):
                p = f(r, b)
                if p is None: none += 1; continue
                e.append(min(outside(p, i) for i in world.items if i.label == n))
        e = np.array(e)
        print(f"  {v:24s} none {none:3d}  >0.3 {np.mean(e>.3):6.1%}  >0.6 {np.mean(e>.6):6.1%}  >1 {np.mean(e>1):6.1%}  mean {e.mean():.3f}")
