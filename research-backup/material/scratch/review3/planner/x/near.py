"""People who are near but not in the way: what do they cost? The robot walks 10 m along y = 0 in a hall 16 m wide."""
import sys, numpy as np
sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/planner/x")
import lab as L
hall = L.Hall((-6.0, -8.0, 16.0, 8.0)); S = {}
S["nobody"] = []
for y in (1.0, 1.5, 2.0):
    S[f"same way, beside at {y}, 0.5 m/s"] = [L.line((-0.5, y), (1, 0), 0.5)]
    S[f"same way, beside at {y}, 1.0 m/s from 4 m behind"] = [L.line((-4.0, y), (1, 0), 1.0)]
    S[f"opposite way at {y}, 1.1 m/s"] = [L.line((9.0, y), (-1, 0), 1.1)]
for d, v in ((1.5, 0.4), (1.5, 0.6), (1.5, 0.9), (2.5, 0.4), (1.2, 1.2)):
    S[f"ahead by {d} same way {v} m/s"] = [L.line((d, 0.0), (1, 0), v)]
for d in (1.2, 2.0):
    S[f"behind by {d} same way 0.5 m/s"] = [L.line((-d, 0.0), (1, 0), 0.5, t0=0.8)]
for y in (1.5, 2.5):
    S[f"to and fro beside at {y}, x 3..7, 1.0 m/s"] = [L.shuttle((3.0, y), (7.0, y), 1.0)]
want = sys.argv[1:]
for name, people in S.items():
    if want and not any(w in name for w in want): continue
    r = L.go(hall, people, (0.0, 0.0, 0.0), (10.0, 0.0), max_time=70.0)
    print(f"{name:48s} {r['mode']:8s} took {r['took']:5.1f} s path {r['path_m']:5.1f} m stood {r['stood']:4.1f} s aside {r['aside']:4.2f} m gap {r['gap_m']:5.2f}", flush=True)
