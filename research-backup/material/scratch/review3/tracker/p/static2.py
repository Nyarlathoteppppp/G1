"""Somebody comes out from behind a wall end / pillar / door frame, or walks along a wall. What does the map lose of the thing, and how long?"""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/tracker/p")
from probe import *
from static1 import missing

def wall_end(y=0.0, x=2.0): return hall().box(x - 0.06, y, 0.0, x + 0.06, 4.5, 2.5)
def doorway(x=2.0): return hall().box(x - 0.06, 0.45, 0.0, x + 0.06, 4.9, 2.5).box(x - 0.06, -4.9, 0.0, x + 0.06, -0.45, 2.5)
def pillar(x=2.0, r=0.2): return hall().cylinder(x, 0.0, 0.0, r, 2.5)
S = {
 "behind wall end, across (gap .1)": (wall_end, lambda v: line((2.42, 3.0), (2.42, -3.0), v, 1.0)),
 "behind wall end, across (gap .3)": (wall_end, lambda v: line((2.6, 3.0), (2.6, -3.0), v, 1.0)),
 "behind pillar, across (gap .1)": (pillar, lambda v: line((2.52, 3.0), (2.52, -3.0), v, 1.0)),
 "before pillar, across (gap .1)": (pillar, lambda v: line((1.48, 3.0), (1.48, -3.0), v, 1.0)),
 "through a doorway, middle": (doorway, lambda v: line((4.5, 0.0), (0.9, 0.0), v, 1.0)),
 "through a doorway, .13 from the frame": (doorway, lambda v: line((4.5, 0.10), (0.9, 0.10), v, 1.0)),
 "round the frame from the side": (doorway, lambda v: Path((0, 2.45, 3.0), (1.0, 2.45, 3.0), (1.0 + 2.9 / v, 2.45, 0.1), (1.0 + 4.4 / v, 0.95, 0.1))),
 "along a wall, gap .08": (lambda: hall().wall(2.8, -4.5, 2.8, 4.5), lambda v: line((2.44, 3.5), (2.44, -3.5), v, 1.0)),
}
if __name__ == "__main__":
    only = sys.argv[1] if len(sys.argv) > 1 else ""; seeds = int(sys.argv[2]) if len(sys.argv) > 2 else 1
    for name, (make, who) in S.items():
        if only not in name: continue
        for v in (0.6, 1.2):
            worst = 0; row = []
            for seed in range(seeds):
                T = min(1.0 + 7.0 / v, 8.0)
                base = [mask(f["m"]) for f in simulate(make(), [], T, seed=seed)]; ever = np.zeros((640, 640), bool); lost_since = np.zeros((640, 640)); longest = 0.0; out = []
                for f, ref in zip(simulate(make(), [who(v)], T, seed=seed), base):
                    now = mask(f["m"]); p = f["people"][0]; c = np.zeros_like(ref); q = centres(ref); keep = (np.abs(q[:, 0]) < 3.5) & (np.abs(q[:, 1]) < 3.0); iy, ix = np.nonzero(ref); c[iy[keep], ix[keep]] = True
                    mis = missing(c, now); had = mis & ever              # was in the map of this very run before, and is gone
                    ever |= now
                    sel = (f["who"] < 0) & (f["xyz"][:, 2] > 0.12) & (f["xyz"][:, 2] < 1.4); xy = f["xyz"][sel][:, :2]
                    img = np.zeros(ref.shape, int); np.add.at(img, (np.floor(xy[:, 1] / CELL).astype(int) + 320, np.floor(xy[:, 0] / CELL).astype(int) + 320), 1)
                    lost_since = np.where(had, lost_since + 0.1, 0.0); longest = max(longest, lost_since.max())
                    out.append((f["t"], int(had.sum()), int((had & (img >= 2)).sum()), int((mis & ~had).sum())))
                o = np.array(out); row.append((o[:, 1].max(), o[:, 2].max(), (o[:, 1] > 2).sum(), longest))
            r = np.array(row)
            print(f"{name:38s} v {v}: cells taken out of the map at most {int(r[:,0].max()):3d} (hit by >=2 returns in the same scan {int(r[:,1].max()):3d}), scans with >2 gone {r[:,2].mean():.1f}, longest gone {r[:,3].max():.1f} s", flush=True)
