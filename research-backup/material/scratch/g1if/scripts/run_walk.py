import sys, json, time, math
sys.path.insert(0, sys.argv[1])
import numpy as np, mujoco
from g1_sim import G1Walker
xml, pol, floor = sys.argv[2], sys.argv[3], sys.argv[4] == "1"
cmds = [tuple(float(v) for v in c.split(",")) for c in sys.argv[5].split(";")]
T = float(sys.argv[6]) if len(sys.argv) > 6 else 10.0
W = G1Walker(xml, pol, floor)
print(f"mujoco {mujoco.__version__}  nu={W.nj}  mass={W.m.body_mass.sum():.2f} kg  lidar height @ q0 = {W.d.site('lidar').xpos[2]:.3f} m")
def dom(x, fs):
    x = x - x.mean(); n = len(x); P = np.abs(np.fft.rfft(x * np.hanning(n), 8 * n))**2; f = np.fft.rfftfreq(8 * n, 1 / fs)
    P[f < 0.4] = 0; k = P.argmax(); return f[k], P[(f > f[k] - .25) & (f < f[k] + .25)].sum() / P.sum()
for c in cmds:
    W.reset(); W.t_pi = W.t_mj = 0; L = []; fell = None; t0 = time.perf_counter()
    for i in range(int(T / W.dt)):
        W.substep(c); d = W.d
        R = d.site("lidar").xmat.reshape(3, 3)
        L.append(np.r_[d.time, d.qpos[:3], W.yaw, d.qvel[:2], d.sensor("lidar_gyro").data, R @ d.sensor("lidar_acc").data - [0, 0, 9.81], d.site("lidar").xpos, R.ravel(), d.sensor("torso_imu_gyro").data])
        if W.fallen: fell = d.time; break
    wall = time.perf_counter() - t0; L = np.array(L)
    print(f"\ncmd vx={c[0]} vy={c[1]} wz={c[2]}: fell={fell}  wall {wall:.2f}s for {L[-1,0]:.1f}s sim  RTF={L[-1,0]/wall:.1f}  (mj_step {W.t_mj/len(L)*1e6:.0f} us/step, policy {W.t_pi/(len(L)/W.decim)*1e6:.0f} us/call)")
    if fell: continue
    S = L[L[:, 0] > 2.0]; fs = 1 / W.dt; yaw = np.unwrap(S[:, 4]); vx = S[:, 5]*np.cos(yaw) + S[:, 6]*np.sin(yaw); vy = -S[:, 5]*np.sin(yaw) + S[:, 6]*np.cos(yaw)
    dur = S[-1, 0] - S[0, 0]
    print(f"  mean body-frame v = ({vx.mean():.3f}, {vy.mean():.3f}) m/s, yaw rate = {(yaw[-1]-yaw[0])/dur:.3f} rad/s; end xy=({L[-1,1]:.2f},{L[-1,2]:.2f}) yaw={math.degrees(np.unwrap(L[:,4])[-1]):.1f} deg; pelvis z {S[:,3].min():.3f}..{S[:,3].max():.3f}")
    RR = S[:, 16:25].reshape(-1, 3, 3)
    up = -RR[:, 2, :]                                  # world z in (inverted) lidar frame; report tilt of torso
    roll, pitch = np.degrees(np.arctan2(RR[:, 2, 1], RR[:, 2, 2])), np.degrees(-np.arcsin(np.clip(RR[:, 2, 0], -1, 1)))
    roll = np.degrees(np.unwrap(np.radians(roll)));
    print(f"  torso roll pk-pk {np.ptp(roll):.2f} deg, pitch pk-pk {np.ptp(pitch):.2f} deg, mean pitch {pitch.mean()-math.degrees(0.0511207):.2f} deg; lidar z pk-pk {np.ptp(S[:,15])*1000:.1f} mm")
    for name, col, un in (("lidar gyro xyz", slice(7, 10), "rad/s"), ("lidar lin acc world xyz", slice(10, 13), "m/s^2")):
        X = S[:, col]
        print(f"  {name}: RMS {np.round(np.sqrt((X**2).mean(0)),3)}  |.| RMS {np.sqrt((X**2).sum(1).mean()):.3f}  peak {np.round(np.abs(X).max(0),2)}  |.| p99 {np.percentile(np.linalg.norm(X,axis=1),99):.2f} max {np.linalg.norm(X,axis=1).max():.2f} {un};  dominant Hz (power share) " + ", ".join("%.2f (%.0f%%)" % (a, b * 100) for a, b in (dom(X[:, k], fs) for k in range(3))))
    for w_ms in (10, 50, 100, 200, 700):
        k = int(w_ms / 1000 / W.dt)
        ang = np.degrees(np.arccos(np.clip((np.einsum('nij,nij->n', RR[:-k], RR[k:]) - 1) / 2, -1, 1))); tr = np.linalg.norm(S[k:, 13:16] - S[:-k, 13:16], axis=1)
        # constant-velocity residual: predict pose k ahead from the previous k window
        print(f"  lidar motion within {w_ms} ms: rot p50/p95/max = {np.percentile(ang,50):.2f}/{np.percentile(ang,95):.2f}/{ang.max():.2f} deg, trans p50/p95/max = {np.percentile(tr,50)*1000:.1f}/{np.percentile(tr,95)*1000:.1f}/{tr.max()*1000:.1f} mm")
