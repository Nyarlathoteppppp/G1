"""The IMU stream stops for a while, one scan is lost, and the safety gate stops the robot, as it does 0.1 s after the last IMU
sample. Is the pose right again when the data are complete? Synthetic walk."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import numpy as np
from exp6_adrift_turn import track
from walks import room, walk2

if __name__ == "__main__":
    w = room()
    a = 6.0
    for v0, w0 in ((0.6, 0.0), (0.6, 0.5), (0.3, 0.7), (0.0, 0.7), (0.0, 1.0)):
        for h in (1.0, 1.5, 1.9):
            stop = a + 0.2
            run = walk2(w, a + h + 3.0, lambda t: v0 if 3.0 < t < stop else 0.0, lambda t: w0 if 3.0 < t < stop else 0.0, start=(-3.0, 0.0))
            line = []
            for lost in (None, 0, 1, 4):
                r = track(run, a, h, lost)
                end = r[-1]
                line.append(f"{'none' if lost is None else lost} lost: not used {sum(not x[3] for x in r):2d}, end {end[1]:.2f} m {end[2]:5.1f} deg{'  WRONG' if end[1] > 0.1 or end[2] > 3 else ''}")
            print(f"{v0:.1f} m/s {w0:.1f} rad/s, no IMU for {h} s, stops after 0.2 s | " + " | ".join(line), flush=True)
