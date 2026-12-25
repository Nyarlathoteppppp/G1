"""Way that the planner expects after a new command, against that of the bench model behind the slew limit of the safety gate, and without it."""
import numpy as np
from realtime.benchmarks.encounters import Body, DT
from realtime.safety.supervisor import SafetyInput, SafetySupervisor
def model(a, b, T, dt=.12):
    v = np.array(a, float); p = np.zeros(3); out = []
    for k in range(int(round(T / dt))):
        for i, (tau, acc) in enumerate(((.35, .8), (.35, .5), (.15, 1.5))):
            v[i] += np.clip((b[i] - v[i]) * (1 - np.exp(-dt / tau)), -acc * dt, acc * dt)
        c, s = np.cos(p[2]), np.sin(p[2]); p += np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]]) * dt; out.append(p.copy())
    return np.array(out)
def real(a, b, T, gate, delay=.06 + .015):
    rng = np.random.default_rng(0); r = Body((0, 0, 0), rng); r._phase = 0
    r.velocity = lambda t: r.v                     # without the sway
    g = SafetySupervisor(); g._armed = True; g._healthy_since = -1.0; t = 0.0
    from collections import deque
    sent = deque(); rel = np.array(a, float); out = []
    r.v = np.array(a, float) * [0.98 if a[0] > 0 else .9, .77, 1.08]; g._last = np.array(a, float); g._t = 0.0
    for n in range(int(round(T / DT))):
        t += DT
        cmd = np.array(b, float)
        if gate:
            o = g.step(SafetyInput(t, .05, 0., cmd, 0., velocity=r.v)); cmd = o.command; assert o.state.value == "active", o
        sent.append((t + delay, cmd.copy()))
        while sent and sent[0][0] <= t: rel = sent.popleft()[1]
        r.step(t, rel); out.append(r.q.copy())
    return np.array(out)
for name, a, b in (("rest>forward", (0, 0, 0), (.5, 0, 0)), ("rest>left", (0, 0, 0), (0, .3, 0)), ("rest>back", (0, 0, 0), (-.3, 0, 0)), ("rest>fwd+left", (0, 0, 0), (.5, .3, 0)), ("forward>back", (.5, 0, 0), (-.3, 0, 0)), ("forward>stop", (.5, 0, 0), (0, 0, 0)), ("left>right", (0, .3, 0), (0, -.3, 0))):
    m, g, n = model(a, b, 3.6), real(a, b, 3.6, True), real(a, b, 3.6, False)
    for ax, i in (("x", 0), ("y", 1)):
        if a[i] == b[i] == 0: continue
        at = np.array([.6, 1.2, 1.8, 2.4, 3.6])
        print(f"{name:14s} {ax}  planner " + " ".join(f"{m[int(round(t/.12))-1,i]:6.2f}" for t in at) + "   behind the gate " + " ".join(f"{g[int(round(t/DT))-1,i]:6.2f}" for t in at) + "   without gate " + " ".join(f"{n[int(round(t/DT))-1,i]:6.2f}" for t in at))
