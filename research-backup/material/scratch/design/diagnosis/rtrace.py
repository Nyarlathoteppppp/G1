"""One replay, call by call. rtrace.py SEED BEFORE NOISE [--set ...]"""
import argparse, numpy as np
import replay as R
ap = argparse.ArgumentParser(); ap.add_argument("seed", type=int); ap.add_argument("before", type=float); ap.add_argument("noise", type=int); ap.add_argument("--set", default=""); ap.add_argument("--after", type=float, default=6.0); ap.add_argument("--eyes", default="real"); ap.add_argument("--until", type=float, default=3.5)
a = ap.parse_args(); R.EYES = R.KINDS[a.eyes]
tr = []; r = R.replay(a.seed, a.before, a.noise, R.make(a.set), a.after, trace=tr); print(r)
tc = R.RUNS[a.seed][0]
for c in tr:
    if not c["free"] or c["t"] > tc - a.before + a.until + 2: continue
    q, p, v = c["q"], c["p"], c["pv"]; d = p - q[:2]; cs, sn = np.cos(q[2]), np.sin(q[2]); b = (cs * d[0] + sn * d[1], -sn * d[0] + cs * d[1])
    print(f"{c['t']:6.2f} x {q[0]:5.2f} y {q[1]:5.2f} yaw {np.degrees(q[2]):5.0f} v {c['v'][0]:5.2f} {c['v'][1]:5.2f} | cmd {c['cmd'][0]:5.2f} {c['cmd'][1]:5.2f} {c['cmd'][2]:5.2f} rel {c['rel'][0]:5.2f} {c['rel'][1]:5.2f} {c['rel'][2]:5.2f} lim {c['limit']:.2f} | person ({p[0]:5.2f},{p[1]:5.2f}) v ({v[0]:4.1f},{v[1]:4.1f}) ahead {b[0]:5.2f} left {b[1]:5.2f} gap {c['g']:5.2f} {c['mode']} ms {c['stats'].get('local_ms',0):.1f}")
