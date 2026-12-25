"""Linear pure pursuit (offset y, heading p) with a prediction that is `d` old when it arrives; next image at the first 0.2 s tick after the answer.
Growth of the loop per update period from the spectral radius of the map between updates."""
import math, sys
import numpy as np

def grows(usage, d, L, v=0.5, dt=0.01, tick=0.2, lag=0.0, T=240.0, continuous=False):
    n = int(T / dt); y = np.zeros(n + 1); p = np.zeros(n + 1); y[0] = .05; w = 0.0
    k_d = int(round(d / dt)); img = 0; busy = True; have = None; act = 0.0
    k = 2 * v / L
    for i in range(n):
        if continuous:
            j = max(i - k_d, 0); cmd = -k * (y[j] / L + p[j])
        else:
            if busy and i - img >= k_d:                       # answer arrives
                have = (y[img], p[img], i, y[i], p[i]); busy = False
                yy, pp = y[img], p[img]                       # believed pose for 'arrival'
            if not busy and i % int(round(tick / dt)) == 0:
                img = i; busy = True
            if have is None: cmd = 0.0
            elif i % 10 == 0 or usage == "hold":
                if usage == "hold": cmd = -k * (have[0] / L + have[1])
                elif usage == "arrival": cmd = -k * (yy / L + pp)
                else: cmd = -k * (y[i] / L + p[i])
        act = cmd if lag == 0 else act + dt / lag * (cmd - act)
        y[i + 1] = y[i] + dt * v * p[i]; p[i + 1] = p[i] + dt * act
        if not continuous and have is not None and usage == "arrival":
            yy += dt * v * pp; pp += dt * act
        if abs(y[i + 1]) > 1e6: return True
    a = np.abs(y[: n // 4]).max(); b = np.abs(y[-n // 4:]).max()
    return b > a

for L in (0.4, 0.6, 1.0):
    row = []
    row.append(("ideal", next((d for d in np.arange(.05, 3, .02) if grows("", d, L, continuous=True)), None)))
    for u in ("hold", "arrival", "reanchored"):
        for lag in (0.0, 0.15):
            row.append((f"{u} lag {lag}", next((round(float(d), 2) for d in np.arange(.02, 3, .02) if grows(u, d, L, lag=lag, T=120)), None)))
    print("L", L, "0.52 L/v =", round(.5205 * L / .5, 2), [(a, None if b is None else round(float(b), 2)) for a, b in row], flush=True)
