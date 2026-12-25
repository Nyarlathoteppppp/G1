"""Replays traces of trace.py through the tracking check: longest time without following, and how much of the asked motion was seen."""
import sys, numpy as np
from realtime.safety.supervisor import SafetyConfig, Tracking
for f in sys.argv[1:]:
    a = np.load(f)
    if a.shape[1] < 8: continue
    for lag, window in ((0.4, 0.5), (0.2, 0.5), (0.4, 0.3)):
        c = SafetyConfig(tracking_lag=lag, tracking_window=window); k = Tracking(c); last, longest, first, shares, prev = a[0, 0], 0.0, None, [], False
        for r in a:
            if r[1] < 0.5: k.reset(); last = r[0]; continue
            v = k.step(min(0.2, r[0] - last), r[2:5], r[5:8]); last = r[0]
            n = np.linalg.norm(k._asked)
            if n > c.tracking_command: shares.append(k._seen @ k._asked / n ** 2)
            longest = max(longest, v)
            if v > c.tracking_time and first is None: first = r[0]
        s = np.array(shares) if shares else np.array([np.nan])
        print(f"{f.split('/')[-1]:40s} lag {lag} window {window}: longest {longest:5.2f} s, over 1.5 s at {first}, share P1/P5/P50 {np.percentile(s, 1):.2f} {np.percentile(s, 5):.2f} {np.percentile(s, 50):.2f}")
