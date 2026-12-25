"""Things that are removed from the map because somebody next to them starts to walk. Matched runs with and without the person."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from scipy.ndimage import distance_transform_edt

def missing(base, now):
    """cells of the matched run without people that have no obstacle within 0.08 m now"""
    d = distance_transform_edt(~now) * CELL if now.any() else np.full(now.shape, 9.0)
    return base & (d > 0.08)

def box(w, x0, y0, x1, y1, h): return w.box(x0, y0, 0.0, x1, y1, h)
scenes = {
 "pillar r0.2, gap .10 beside": (lambda: hall().cylinder(2.0, 0.0, 0.0, 0.20, 2.5), (2.0, -0.52), (2.0, -3.5)),
 "pillar r0.2, gap .10 behind": (lambda: hall().cylinder(2.5, 0.0, 0.0, 0.20, 2.5), (1.98, 0.0), (1.98, -3.5)),
 "pillar r0.05, gap .10 beside": (lambda: hall().cylinder(2.0, 0.0, 0.0, 0.05, 2.5), (2.0, -0.37), (2.0, -3.5)),
 "wall, back 5 cm from it": (lambda: hall().wall(2.8, -4.0, 2.8, 4.0), (2.47, 0.0), (2.47, -3.5)),
 "wall end (door frame) .10": (lambda: hall().wall(2.0, 0.0, 2.0, 4.0), (2.0, -0.38), (2.0, -3.5)),
 "table .8x.8x.75, gap .05": (lambda: box(hall(), 1.6, 0.0, 2.4, 0.8, 0.75), (2.0, -0.27), (2.0, -3.5)),
 "crate .5x.5x.6, gap .05": (lambda: box(hall(), 1.75, 0.0, 2.25, 0.5, 0.60), (2.0, -0.27), (2.0, -3.5)),
}
if __name__ == "__main__":
    only = sys.argv[1] if len(sys.argv) > 1 else ""
    for name, (make, a, b) in scenes.items():
        if only not in name: continue
        for legs in (False, True):
            start = 3.0; T = 7.0
            base = [mask(f["m"]) for f in simulate(make(), [], T)]
            out = []
            for f, ref in zip(simulate(make(), [line(a, b, 1.0, start, legs=legs)], T), base):
                near = np.zeros_like(ref); c = centres(ref); keep = np.linalg.norm(c - a, axis=1) < 1.2
                iy, ix = np.nonzero(ref); near[iy[keep], ix[keep]] = True
                mis = missing(near, mask(f["m"])); n = int(mis.sum())
                static = (f["who"] < 0) & (f["xyz"][:, 2] > 0.12) & (f["xyz"][:, 2] < 1.4)
                q = f["xyz"][static][:, :2]; img = np.zeros_like(ref, int); np.add.at(img, (np.floor(q[:, 1] / CELL).astype(int) + 320, np.floor(q[:, 0] / CELL).astype(int) + 320), 1)
                seen = int((mis & (img >= 2)).sum()); out.append((f["t"], int(near.sum()), n, seen))
            o = np.array(out); late = o[o[:, 0] > start - 0.5]; bad = late[late[:, 2] > 2]
            print(f"{name:30s} legs {int(legs)}: thing has {int(late[0,1])} cells; missing before the start {int(late[late[:,0]<=start][:,2].max())}, at most {int(late[:,2].max())} (of those hit by >=2 returns in that very scan {int(late[:,3].max())}), scans with >2 missing {len(bad)}, last at start+{(bad[-1,0]-start) if len(bad) else 0:.1f} s", flush=True)
