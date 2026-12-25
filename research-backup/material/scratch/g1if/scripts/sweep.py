import sys, math
sys.path.insert(0, sys.argv[1])
import numpy as np
from g1_sim import G1Walker
W = G1Walker(sys.argv[2], sys.argv[3], sys.argv[4] == "1")
def run(prof, T):
    W.reset(); L = []
    for i in range(int(T / W.dt)):
        t = i * W.dt; W.substep(prof(t)); d = W.d; y = W.yaw
        L.append([t, d.qpos[0], d.qpos[1], y, d.qvel[0]*math.cos(y)+d.qvel[1]*math.sin(y), -d.qvel[0]*math.sin(y)+d.qvel[1]*math.cos(y), d.qpos[2]])
        if W.fallen: return np.array(L), t
    return np.array(L), None
print("steady state (10 s, mean over t>3 s)   cmd -> achieved")
for c in [(.1,0,0),(.2,0,0),(.3,0,0),(.5,0,0),(.8,0,0),(1.,0,0),(1.2,0,0),(1.5,0,0),(-.3,0,0),(-.5,0,0),(0,.2,0),(0,.3,0),(0,.5,0),(0,0,.2),(0,0,.5),(0,0,1.),(0,0,1.57),(.5,0,.5),(.8,0,1.),(.3,.3,0)]:
    L, f = run(lambda t: c, 10)
    if f: print(f"  {c} FELL at {f:.2f} s"); continue
    S = L[L[:,0] > 3]; y = np.unwrap(S[:,3]); print(f"  cmd {c} -> vx {S[:,4].mean():+.3f} vy {S[:,5].mean():+.3f} wz {(y[-1]-y[0])/(S[-1,0]-S[0,0]):+.3f}   vx ripple std {S[:,4].std():.3f} vy {S[:,5].std():.3f}")
def ma(x, w=0.8): k = int(w / W.dt); return np.convolve(x, np.ones(k) / k, "valid"), k
print("stop response: v cmd for 5 s then zero")
for v in (0.3, 0.5, 0.8, 1.0):
    D = []; TT = []
    for off in (0, .1, .2, .3, .4, .5, .6, .7):
        t1 = 5 + off; L, f = run(lambda t: (v, 0, 0) if t < t1 else (0, 0, 0), 10)
        if f: D.append(np.nan); continue
        i = int(t1 / W.dt); fwd = (L[i:,1]-L[i,1])*math.cos(L[i,3]) + (L[i:,2]-L[i,2])*math.sin(L[i,3])
        D.append(fwd.max()); TT.append(L[i:,0][np.argmax(fwd > 0.95 * fwd.max())] - t1)
    print(f"  {v} m/s: forward travel after zero command: mean {np.nanmean(D):.3f} max {np.nanmax(D):.3f} m; time to 95% of it: mean {np.mean(TT):.2f} max {np.max(TT):.2f} s")
print("start response: 0 for 2 s then v")
for v in (0.3, 0.5, 0.8):
    L, f = run(lambda t: (0, 0, 0) if t < 2 else (v, 0, 0), 8); s, k = ma(L[:,4]); ts = L[k-1:,0] - 0.4; ss = s[ts > 5].mean()
    print(f"  {v}: gait-averaged vx reaches 63% at {ts[np.argmax((s > .63*ss) & (ts > 2))]-2:.2f} s, 90% at {ts[np.argmax((s > .9*ss) & (ts > 2))]-2:.2f} s (steady {ss:.3f})")
for w in (0.5, 1.0):
    L, f = run(lambda t: (0, 0, w) if 2 < t < 7 else (0, 0, 0), 10); y = np.unwrap(L[:,3]); i = int(7 / W.dt); r = np.gradient(y, W.dt); s, k = ma(r); ts = L[k-1:,0] - 0.4; ss = s[(ts > 4) & (ts < 6)].mean()
    print(f"  wz {w}: 90% at {ts[np.argmax((s > .9*ss) & (ts > 2))]-2:.2f} s (steady {ss:.3f}); yaw overshoot after zero command {math.degrees(y[i:].max()-y[i]):.1f} deg")
