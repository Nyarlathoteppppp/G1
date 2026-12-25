"""Somebody walks past a pillar, never closer than 0.7 m to its middle, and turns round where its shadow begins. The robot glides along."""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime.simulation.world import Walker
def place(edge, turn, x, speed, velocity, py):
    t0 = 0.5 + (3.0 - turn) / speed; eye = np.array(velocity) * t0
    d = np.array([x, turn]) - eye; a = np.arctan2(d[1], d[0]) - np.arcsin(edge / np.linalg.norm(d))
    u = np.array([np.cos(a), np.sin(a)]); n = np.array([u[1], -u[0]]); n = n if n[0] < 0 else -n
    return t0, eye + (py - eye[1]) / u[1] * u + 0.25 * n
if __name__ == "__main__":
    every = []
    for x, py in ((1.6, -1.5), (0.8, -1.0)):
        for v in ((0.0, 0.0), (0.1, 0.0), (-0.1, 0.0), (0.25, 0.0) if x > 1 else (-0.25, 0.0)):
            for edge in (0.2, 0.1, 0.0, -0.1):
                t0, c = place(edge, -2.7, x, 1.2, v, py); e = []
                for seed in range(2):
                    w = T.hall(Walker([(x, 3.0), (x, -2.7)], speed=1.2, start=0.5, loop=True)); w.cylinder(*c, 0.0, 0.25, 2.5)
                    for t, local, p, vel in T.watch(w, t0 + 1.8, seed, velocity=v):
                        if t < 1.5 or 0 <= t - t0 < 0.35: continue
                        k = T.nearest(local, p[0])
                        if k is None or np.linalg.norm(k.position - p[0]) > 0.9: e.append([np.nan] * 3); continue
                        e.append([k.position[0] - p[0][0], k.velocity[0], np.linalg.norm(k.position - p[0])])
                e = np.array(e); every.append(e)
                print(f"line x {x} robot {v[0]:4.1f} m/s edge {edge:4.1f} pillar {np.round(c,2)}: lost {np.isnan(e[:,0]).sum():2d}  aside worst {np.nanmax(np.abs(e[:,0])):.2f}  sideways speed worst {np.nanmax(np.abs(e[:,1])):.2f} rms {np.sqrt(np.nanmean(e[:,1]**2)):.3f}", flush=True)
    e = np.concatenate(every); print(f"ALL lost {np.isnan(e[:,0]).sum()} of {len(e)}  aside p99 {np.nanquantile(np.abs(e[:,0]),.99):.3f} worst {np.nanmax(np.abs(e[:,0])):.3f}  sideways p99 {np.nanquantile(np.abs(e[:,1]),.99):.3f} worst {np.nanmax(np.abs(e[:,1])):.3f} over 0.2 m/s {np.nanmean(np.abs(e[:,1])>.2):.3f}")
