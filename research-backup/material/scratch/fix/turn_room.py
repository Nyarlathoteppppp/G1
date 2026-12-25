"""Which room a turn on the spot needs with the present planner: hallways, open at both ends, ideal walk with contact and creep."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/wt_find")
import numpy as np
from multiprocessing import Pool
from t_turn import walk, Room

def one(a):
    w, off, yaw, s = a
    room = Room().box(-3, w / 2, 3, w / 2 + 0.2).box(-3, -w / 2 - 0.2, 3, -w / 2)
    e = room.esdf(); i = np.floor((np.array([0.0, off]) - room.origin) / room.cell).astype(int); c = []
    t, mode, q = walk(room, (-0.05, off, 0.0), (0.0, off), yaw, 60.0, drift=(0.0, 0.02, 0.02), seed=s, contacts=c)
    return w, off, round(float(e[i[1], i[0]]), 3), mode, t, c[0]

if __name__ == "__main__":
    cases = [(w, off, yaw, s) for w in map(float, sys.argv[1:]) for off in (0.0, 0.05, 0.1) for yaw in (1.57, 3.1, -2.2) for s in (1, 2)]
    with Pool(2) as p: rows = p.map(one, cases, chunksize=1)
    for w in sorted({r[0] for r in rows}):
        for off in (0.0, 0.05, 0.1):
            r = [x for x in rows if x[:2] == (w, off)]
            ok = [x for x in r if x[3] == "arrived"]
            print(f"hall {w:.2f} m, {off:.2f} beside the middle, room {r[0][2]:.3f}: {len(ok)}/{len(r)} arrived, time {np.median([x[4] for x in ok]) if ok else np.nan:.0f} s, longest {max([x[4] for x in ok], default=np.nan):.0f} s, with contact {sum(x[5] > 0 for x in r)}")
