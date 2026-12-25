"""Observation age seen by the controller for different queue policies. Pure arithmetic simulation, not a robot test."""
import random, statistics as st
def sim(cam_ms, p50, p95, policy, T=600_000, post=0.0, seed=1):
    r = random.Random(seed); sg = max((p95 - p50) / 1.645, 0.0)
    t, res, nxt, busy = 0.0, [], 0, 0.0                    # res: (publish time, capture time)
    k = 0
    while t < T:
        newest = int(t // cam_ms)                          # index of newest frame available at t
        if policy == 'fifo':
            if k > newest: t = k * cam_ms; newest = k
            f = k; k += 1
        else:                                              # latest-frame-only
            if newest < k: t = k * cam_ms; newest = k
            f = newest; k = newest + 1
        L = max(1.0, r.gauss(p50, sg)); t += L
        res.append((t + post, f * cam_ms))
    ages, j = [], -1
    for q in range(5000, int(res[-1][0]), 10):             # controller samples the newest result at 100 Hz
        while j + 1 < len(res) and res[j + 1][0] <= q: j += 1
        if j >= 0: ages.append(q - res[j][1])
    ages.sort(); n = len(ages)
    drop = 1 - len(res) / (res[-1][0] / cam_ms)
    return ages[n // 2], ages[int(.95 * n)], ages[-1], 1000 / st.mean(b[0] - a[0] for a, b in zip(res, res[1:])), drop
for name, cam, a, b, post in (('M1 Pro cached, 200 ms sampling', 200, 671, 731, 0), ('Orin NX est., 30 Hz camera', 33.3, 120, 150, 0), ('Orin NX est., 10 Hz camera', 100, 120, 150, 0),
                              ('Thor paper step, 30 Hz', 33.3, 95, 105, 0), ('LAN GPU request, 30 Hz', 33.3, 384, 450, 25)):
    for p in ('latest', 'fifo'):
        m, q, mx, hz, d = sim(cam, a, b, p, T=60_000 if p == 'fifo' else 600_000, post=post)
        print(f'{name:34s} {p:6s} age P50 {m:7.0f}  P95 {q:7.0f}  max {mx:7.0f} ms  output {hz:4.1f} Hz  dropped {max(d,0):.0%}')
