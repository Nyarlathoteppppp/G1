"""SYNTHETIC test: MID-360-like cloud + known poses + random 2560-d features -> LingBot-Navi memory.npz.
Uses the repository's own functions unchanged. No model weights are involved."""
import sys, time, json, math
from pathlib import Path
sys.path.insert(0, '/home/user/robbyant/lingbot-navi')
import numpy as np, torch
from lingbot_navi.spatial_memory.observations import prepare_observations
from lingbot_navi.spatial_memory.features import qwen_image_geometry
from lingbot_navi.spatial_memory.builder import MemoryBuilder
from lingbot_navi.spatial_memory.preparation import prepare_memory
from lingbot_navi.spatial_memory.settings import PreparationSettings
from lingbot_navi.spatial_memory.io import write_npz, write_prepared_memory
from lingbot_navi.navigation_transformer.api import _load_memory
torch.set_num_threads(4)
OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
rng = np.random.default_rng(0)

# ---- synthetic room: interior box + furniture boxes (min, max) in metres
ROOM = np.array([[0, 0, 0], [8, 6, 2.8]], float)
BOX = np.array([[[3.0, .4, 0], [4.2, 1.2, .75]], [[5.5, .2, 0], [7.5, 1.1, .9]], [[7.3, 3.2, 0], [7.9, 5.2, 2.0]],
                [[2.0, 4.8, 0], [3.8, 5.8, .45]], [[4.6, 4.4, 0], [5.0, 4.8, 1.1]], [[5.2, 2.6, 0], [5.7, 3.1, .5]]], float)
def cast(o, d):
    """first hit distance along unit rays"""
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / d
        t = np.max(np.stack([(ROOM[0] - o) * inv, (ROOM[1] - o) * inv]), 0).min(-1)
        for lo, hi in BOX:
            a, b = (lo - o) * inv, (hi - o) * inv
            tn, tf = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
            hit = (tn > 1e-6) & (tn <= tf)
            t = np.where(hit & (tn < t), tn, t)
    return t
def Rx(a): c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
def Ry(a): c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
def Rz(a): c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
def T(R, t): m = np.eye(4); m[:3, :3] = R; m[:3, 3] = t; return m

# ---- G1 URDF (unitree_ros 743b282, g1_29dof_rev_1_0): sensors in torso_link
T_torso_cam_urdf = T(Ry(0.8307767239493009), [0.0576235, 0.01753, 0.42987])
T_torso_cam_level = T(np.eye(3), [0.0576235, 0.01753, 0.42987])
T_torso_lidar = T(Ry(0.05112069379091391) @ Rx(math.pi), [0.0002835, 0.00003, 0.428434])
TORSO_Z = 0.793 + 0.044          # MuJoCo pelvis height + waist offset: nominal, real standing height to be verified
def torso(tm):                   # 0.6 m/s forward with slow yaw sweep
    return T(Rz(math.radians(35) * math.sin(2 * math.pi * tm / 8)), [1.2 + 0.6 * tm, 2.2, TORSO_Z])

RATE = 200000
def lidar_world(t0, t1):
    pts = []
    for k in range(int(round(t0 * 10)), int(round(t1 * 10))):
        n = RATE // 10
        az = rng.uniform(-np.pi, np.pi, n); el = np.radians(rng.uniform(-7, 52, n))   # uniform approximation, NOT the real Livox pattern
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)
        Tw = torso(k / 10) @ T_torso_lidar
        dw = d @ Tw[:3, :3].T; o = Tw[:3, 3]
        r = cast(o, dw) + rng.normal(0, .02, n)
        keep = r > .1
        pts.append((o + dw * r[:, None])[keep])
    return np.concatenate(pts)

CAMS = {  # name: (W, H, K, mount)
 'level_640x480_hfov90 (trained-like)': (640, 480, np.array([[320., 0, 320], [0, 320., 240], [0, 0, 1]]), T_torso_cam_level),
 'level_1280x720_69x42 (D435i colour if levelled)': (1280, 720, np.array([[640 / math.tan(math.radians(34.5)), 0, 640], [0, 360 / math.tan(math.radians(21)), 360], [0, 0, 1]]), T_torso_cam_level),
 'urdf_pitch47.6_1280x720_69x42 (G1 D435i as mounted)': (1280, 720, np.array([[640 / math.tan(math.radians(34.5)), 0, 640], [0, 360 / math.tan(math.radians(21)), 360], [0, 0, 1]]), T_torso_cam_urdf),
}
def project(P, Tw, K, W, H):
    q = (P - Tw[:3, 3]) @ Tw[:3, :3]           # FLU camera frame
    q = q[q[:, 0] > .1]
    u = K[0, 0] * (-q[:, 1] / q[:, 0]) + K[0, 2]; v = K[1, 1] * (-q[:, 2] / q[:, 0]) + K[1, 2]
    m = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    return u[m], v[m], q[m, 0]
def gt_depth(Tw, K, W, H, u, v):
    d = np.stack([np.ones_like(u), -(u - K[0, 2]) / K[0, 0], -(v - K[1, 2]) / K[1, 1]], -1)
    n = np.linalg.norm(d, axis=-1, keepdims=True)
    return cast(Tw[:3, 3], (d / n) @ Tw[:3, :3].T) / n[..., 0]

def patch_grid_depth(u, v, z, W, H, geo, *, min_pts=1, band=0.25):
    """Aggregate LiDAR points per 32x32 patch of the padded canvas: front surface band, then point nearest the patch centre."""
    R, C = geo['input_height'] // 32, geo['input_width'] // 32
    cu = u * geo['content_width'] / W + geo['padding_left']; cv = v * geo['content_height'] / H + geo['padding_top']
    idx = (cv // 32).astype(int) * C + (cu // 32).astype(int)
    r2 = (cu % 32 - 16) ** 2 + (cv % 32 - 16) ** 2
    zmin = np.full(R * C, np.inf); np.minimum.at(zmin, idx, z)
    cnt = np.bincount(idx, minlength=R * C)
    front = z <= zmin[idx] + band
    order = np.lexsort((r2[front], idx[front])); ii = idx[front][order]; zz = z[front][order]
    first = np.unique(ii, return_index=True)
    out = np.zeros(R * C, np.float32); out[first[0]] = zz[first[1]]
    out[cnt < min_pts] = 0
    return out.reshape(R, C), cnt.reshape(R, C)

print('== valid patches vs accumulation window (robot moving 0.6 m/s, camera frame at end of window) ==')
for name, (W, H, K, mount) in CAMS.items():
    geo = qwen_image_geometry(W, H, input_height=480, input_width=640)
    R, C = 15, 20
    cu = (np.arange(C) + .5) * 32; cv = (np.arange(R) + .5) * 32
    uu = (cu - geo['padding_left']) * W / geo['content_width']; vv = (cv - geo['padding_top']) * H / geo['content_height']
    U, V = np.meshgrid(uu, vv); inside = (U >= 0) & (U < W) & (V >= 0) & (V < H)
    for win in (.1, .5, 1., 2., 5.):
        t_end = 5.0; P = lidar_world(t_end - win, t_end); Tw = torso(t_end) @ mount
        u, v, z = project(P, Tw, K, W, H)
        # (a) naive: sparse depth image fed directly, repository samples ONE pixel per patch centre
        img = np.zeros((H, W), np.float32); o = np.argsort(-z); img[v[o].astype(int), u[o].astype(int)] = z[o]
        feats = torch.zeros(R, C, 4)
        a = prepare_observations(feats, img, K, Tw, None, min_depth=.1, max_depth=10., patch_height=32, patch_width=32, **geo)
        # (b) per-patch aggregation, passed as a patch-resolution depth map (see make_patch_level_inputs)
        g, cnt = patch_grid_depth(u, v, z, W, H, geo)
        gt = gt_depth(Tw, K, W, H, U, V)
        ok = (g > 0) & inside
        e = np.abs(g - gt)[ok]
        dens = cnt[inside]
        print(f"{name[:52]:52s} win={win:3.1f}s in_img={len(u):6d} naive_centre={a.after_point_filter/inside.sum():6.1%} "
              f"agg>=1pt={ok.sum()/inside.sum():6.1%} >=5pt={(dens>=5).mean():6.1%} median_pts={np.median(dens):5.0f} "
              f"|dz| med={np.median(e) if len(e) else np.nan:.3f} p90={np.percentile(e,90) if len(e) else np.nan:.3f} <0.16m={np.mean(e<.16) if len(e) else np.nan:.1%}")

print('\n== end-to-end memory build with repository functions ==')
def make_patch_level_inputs(g, W, H, K, geo):
    """Express a patch-resolution depth map so the unchanged unproject_patches reads exactly g[r,c] at each patch centre."""
    # Full canvas treated as content: depth map = R x C covers the padded canvas; K must be moved to canvas/32 pixel units.
    sx, sy = geo['content_width'] / W, geo['content_height'] / H
    Kc = K.copy(); Kc[0] *= sx; Kc[1] *= sy; Kc[0, 2] += geo['padding_left']; Kc[1, 2] += geo['padding_top']
    Kp = Kc.copy(); Kp[:2] /= 32
    return g.astype(np.float32), Kp, dict(input_height=geo['input_height'], input_width=geo['input_width'], patch_height=32, patch_width=32)

results = {}
for name, (W, H, K, mount) in CAMS.items():
    geo = qwen_image_geometry(W, H, input_height=480, input_width=640)
    for source in ('dense_gt', 'lidar_1s'):
        gen = torch.Generator().manual_seed(0)
        b = MemoryBuilder(voxel_size=.04, feature_dim=2560, max_voxels=100000, preferred_min_depth=2., preferred_max_depth=5., generator=gen)
        t_obs = t_fuse = 0; nobs = nframes = 0
        P_all = {}
        for i, tm in enumerate(np.arange(1.0, 8.01, .5)):           # 2 Hz keyframes over 7 s
            Tw = torso(tm) @ mount
            if source == 'dense_gt':
                cu = (np.arange(20) + .5) * 32; cv = (np.arange(15) + .5) * 32
                U, V = np.meshgrid((cu - geo['padding_left']) * W / geo['content_width'], (cv - geo['padding_top']) * H / geo['content_height'])
                g = np.where((U >= 0) & (U < W) & (V >= 0) & (V < H), gt_depth(Tw, K, W, H, U, V), 0).astype(np.float32)
            else:
                g, _ = patch_grid_depth(*project(lidar_world(tm - 1., tm), Tw, K, W, H), W, H, geo)
            d, Kp, pg = make_patch_level_inputs(g, W, H, K, geo)
            f = torch.randn(15, 20, 2560); rgb = torch.rand(15, 20, 3)
            t = time.perf_counter()
            obs = prepare_observations(f, d, Kp, Tw, rgb, min_depth=.1, max_depth=10., **pg)
            t_obs += time.perf_counter() - t; t = time.perf_counter()
            from scipy.spatial.transform import Rotation
            pose7 = torch.from_numpy(np.r_[Tw[:3, 3], Rotation.from_matrix(Tw[:3, :3]).as_quat()].astype(np.float32))
            b.add_observation(obs, frame_name=f'{i:06d}', frame_pose=pose7)
            t_fuse += time.perf_counter() - t; nobs += len(obs.positions); nframes += 1
        m = b.finalize()
        results[name, source] = m
        vox = len({tuple(x) for x in np.floor(m.positions / .32).astype(int)})
        print(f"{name[:46]:46s} {source:8s} frames={nframes} patch_obs={nobs} voxels4cm={len(m.positions)} voxels32cm={vox} "
              f"prepare_obs={1e3*t_obs/nframes:.1f} ms/frame fuse={1e3*t_fuse/nframes:.1f} ms/frame")
    a = {tuple(x) for x in np.floor(results[name, 'dense_gt'].positions / .32).astype(int)}
    c = {tuple(x) for x in np.floor(results[name, 'lidar_1s'].positions / .32).astype(int)}
    print(f"    32 cm voxels: dense {len(a)}, lidar {len(c)}, dense covered by lidar {len(a&c)/len(a):.1%}, lidar voxels outside dense {len(c-a)/max(1,len(c)):.1%}")

m = results['level_640x480_hfov90 (trained-like)', 'lidar_1s']
raw = OUT / 'block0' / 'spatial_mem.npz'
t = time.perf_counter(); write_npz(raw, positions=m.positions, features=m.features, rgb=m.rgb, counts=m.counts); t1 = time.perf_counter()
prep = PreparationSettings()
arrays, tf = prepare_memory([raw], ['block0'], 'synthetic', preparation=prep); t2 = time.perf_counter()
meta = dict(format='lingbot-navi-memory-v1', scene_key='synthetic', block_ids=['block0'], feature_dim=2560, coordinate_frame='independent_block_local_meters', preparation=dict(voxel_size=prep.voxel_size, rotation_degrees=list(prep.rotation_degrees), seed=prep.seed))
write_prepared_memory(OUT / 'memory.npz', arrays, meta, compressed=False); t3 = time.perf_counter()
ck = json.loads(json.load(open(sys.argv[2]))['__metadata__']['lingbotnavi'])
mem = _load_memory(OUT / 'memory.npz', feature_dim=2560, checkpoint_metadata=ck); t4 = time.perf_counter()
print('\nround trip accepted by _load_memory:', {k: (tuple(v.shape), str(v.dtype)) for k, v in mem.items()})
back = (arrays['memory_xyz'] - tf[0][:3, 3]) @ tf[0][:3, :3]
src = {tuple(np.round(x, 3)) for x in m.positions}
print('prepared->world via inverse transform matches source points:', np.mean([tuple(np.round(x, 3)) in src for x in back]))
print(f'write_npz(compressed) {t1-t:.2f}s prepare {t2-t1:.2f}s write_uncompressed {t3-t2:.3f}s _load_memory {t4-t3:.3f}s')
