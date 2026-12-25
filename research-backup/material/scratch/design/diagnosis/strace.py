"""One run of the stress scene, call by call. strace.py KIND SEED [--set ...]"""
import argparse, numpy as np
import stress as S
from replay import make
from common import hull_gap
ap = argparse.ArgumentParser(); ap.add_argument("kind"); ap.add_argument("seed", type=int); ap.add_argument("--set", default="")
a = ap.parse_args(); tr = []; r = S.one(a.kind, a.seed, make(a.set), trace=tr); print(r)
p0 = S.LAST["p"]; tt = p0.turned or 0
for c in tr:
    if not tt - 2.5 < c["t"] < tt + 3.6: continue
    q, (p, v), o = c["q"], c["people"][0], c["out"]; tk = c["tracks"][0].velocity[1] if c["tracks"] else np.nan
    print(f"{c['t']-tt:+5.2f} robot {q[0]-p0.x0:+.2f} beside the line, y {q[1]:5.2f} yaw {np.degrees(q[2]):4.0f} v {c['v'][0]:5.2f} {c['v'][1]:5.2f} cmd {o.command[0]:5.2f} {o.command[1]:5.2f} {o.command[2]:5.2f} lim {o.speed_limit:.2f} | person {p[1]-q[1]:+5.2f} along, v {v[1]:+.1f} told {tk:+.2f} gap {float(hull_gap(q, p)):5.2f} {o.mode.value} {c['stats'].get('local_ms',0):.0f} ms")
