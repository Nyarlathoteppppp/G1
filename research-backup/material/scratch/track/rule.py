"""Longest time that a rule holds "the robot does not follow", on traces of trace.py. Columns: t, active, cmd xyw, v xy."""
import sys, numpy as np
def runs(t, bad, reset):
    """Accumulated time of `bad`, set back by `reset`; anything else leaves it as it is."""
    s, out = 0.0, np.zeros(len(t))
    for k in range(1, len(t)):
        s = 0.0 if reset[k] else s + (t[k] - t[k - 1] if bad[k] else 0.0)
        out[k] = s
    return out
def low(x, dt, tau):
    y = np.zeros_like(x)
    for k in range(1, len(x)): y[k] = y[k - 1] + (x[k] - y[k - 1]) * min(1.0, dt[k] / tau)
    return y
for f in sys.argv[1:]:
    a = np.load(f); a = a[a[:, 1] > 0]; t, c, v = a[:, 0], a[:, 2:4], a[:, 5:7]; dt = np.clip(np.diff(t, prepend=t[0]), 0, 0.2)
    n = np.hypot(*c.T); al = (c * v).sum(1) / np.maximum(n, 1e-9); m = t > 10.0
    old = runs(t, (n > .25) & (al < .2 * n), ~((n > .25) & (al < .2 * n)))
    pause = runs(t, (n > .25) & (al < .2 * n), (n > .25) & (al >= .2 * n))
    print(f.split("/")[-1], "| now: longest %.2f s" % old[m].max(), "| paused while slow: %.2f" % pause[m].max(), end=" ")
    for tau in (0.3, 0.5):
        e = low(low(c, dt, 0.4), dt, tau); w = low(v, dt, tau); ne = np.hypot(*e.T); aw = (e * w).sum(1) / np.maximum(ne, 1e-9)
        for th in (0.2, 0.25):
            r = runs(t, (ne > th) & (aw < .2 * ne), (ne > th) & (aw >= .2 * ne)); k = np.flatnonzero((r > 1.5) & m)
            print(f"| tau {tau} th {th}: longest {r[m].max():.2f}, 1.5 s at", f"{t[k[0]]:.2f}" if len(k) else "never", end=" ")
    print()
