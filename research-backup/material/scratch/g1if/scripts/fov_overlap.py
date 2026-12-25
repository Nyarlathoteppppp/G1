"""What can the factory head camera see / colour?  Geometry only (URDF pose + nominal FOV), torso upright, flat floor."""
import numpy as np
P = 0.8307767239493009; HC = 0.42987; HL = 0.428434                      # torso_link -> d435 pitch, z; lidar z
PELVIS = 0.77; Z0 = 0.044                                               # walking pelvis height (sim) and torso offset
hc, hl = PELVIS + Z0 + HC, PELVIS + Z0 + HL
print(f"camera height {hc:.3f} m, lidar height {hl:.3f} m (repo measured lidar height standing: 1.235 m)")
Ry = lambda a: np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
def cam(hf, vf, pitch, name, h=hc):
    th, tv = np.tan(np.radians(hf / 2)), np.tan(np.radians(vf / 2)); R = Ry(pitch)
    top, bot = np.degrees(pitch) - vf / 2, np.degrees(pitch) + vf / 2
    far = h / np.tan(np.radians(top)) if top > 0 else np.inf; near = h / np.tan(np.radians(bot)) if bot < 90 else 0
    print(f"{name}: pitch {np.degrees(pitch):.1f} deg down, elevation {-top:+.1f} .. {-bot:+.1f} deg; floor visible (centre line) {near:.2f} .. {far:.2f} m; max visible height on a wall at 1/1.5/2/3/5 m: " + ", ".join(f"{max(0, h - d*np.tan(np.radians(top))):.2f}" for d in (1, 1.5, 2, 3, 5)))
    return R, th, tv
def lidar_dirs(n=400000, seed=0):                                      # MID-360: 360 deg x (-7..+52) deg in its own frame, uniform over solid angle
    r = np.random.default_rng(seed); az = r.uniform(-np.pi, np.pi, n); s = r.uniform(np.sin(np.radians(-7)), np.sin(np.radians(52)), n); c = np.sqrt(1 - s*s)
    v = np.c_[c*np.cos(az), c*np.sin(az), s]
    RL = Ry(0.05112069379091391) @ np.diag([1.0, -1.0, -1.0]); return v @ RL.T
D = lidar_dirs(); el = np.degrees(np.arcsin(D[:, 2])); print(f"lidar elevation coverage in torso frame: {el.min():.1f} .. {el.max():.1f} deg; level line of sight only up to {el.max():.1f} deg above horizon")
rooms = {"open hall 10x8 m, ceiling 3 m": (10, 8, 3), "corridor 2 m wide x 20 m, ceiling 2.6 m": (20, 2, 2.6)}
for nm, (Lx, Ly, H) in rooms.items():
    with np.errstate(divide="ignore"):
        t = np.min(np.c_[np.where(D[:, 0] > 0, Lx/2 / D[:, 0], -Lx/2 / D[:, 0]), np.where(D[:, 1] > 0, Ly/2 / D[:, 1], -Ly/2 / D[:, 1]), np.where(D[:, 2] < 0, -hl / D[:, 2], (H - hl) / D[:, 2])], axis=1)
    X = D * t[:, None] + [0, 0, hl]
    for name, hf, vf, pit in (("factory colour 69x42 @47.6", 69, 42, P), ("factory depth 87x58 @47.6", 87, 58, P), ("re-mounted colour 69x42 @22.3 (CMU mount)", 69, 42, np.radians(22.3)), ("re-mounted colour 69x42 @10", 69, 42, np.radians(10))):
        R, th, tv = Ry(pit), np.tan(np.radians(hf/2)), np.tan(np.radians(vf/2)); q = (X - [0.057, 0.0175, hc]) @ R
        m = (q[:, 0] > 0.1) & (abs(q[:, 1]) < th * q[:, 0]) & (abs(q[:, 2]) < tv * q[:, 0]); z = X[m, 2]
        print(f"  {nm} | {name}: {m.mean()*100:.1f}% of lidar points inside image; of those on floor {np.mean(z < .02)*100:.0f}%; median range {np.median(np.linalg.norm(X[m]-[0,0,hl],axis=1)):.2f} m, p95 {np.percentile(np.linalg.norm(X[m]-[0,0,hl],axis=1),95):.2f} m; highest coloured point {z.max():.2f} m")
cam(69, 42, P, "D435i colour (69x42)"); cam(87, 58, P, "D435i depth (87x58)"); cam(69, 42, np.radians(22.3), "re-mounted 22.3 deg"); cam(69, 42, np.radians(10), "re-mounted 10 deg")
