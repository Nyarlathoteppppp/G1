import pickle, sys, gc, numpy as np
z = pickle.load(open(sys.argv[1], "rb")); v = float(sys.argv[3])
shots, poses = z["shots"], z["poses"]
keys, count, first, xyz, rgb, views = [], [], [0], [], [], []
for t, n, b in shots:
    for k, (p, c, w) in b.items():
        keys.append(k); count.append(len(p)); assert not len(p) or np.abs(p).max() < 8000 * v; xyz.append(np.round(p / v * 4).astype(np.int16).reshape(-1, 3)); rgb.append(c); views.append(np.minimum(w, 255).astype(np.uint8))
    first.append(len(keys)); b.clear()
np.savez(sys.argv[2], voxel=v, t=np.array([s[0] for s in shots]), n=np.array([s[1] for s in shots]), first=np.array(first), key=np.array(keys, np.uint64) if min(keys) >= 0 else np.array(keys), count=np.array(count),
         xyz=np.concatenate(xyz), rgb=np.concatenate(rgb), views=np.concatenate(views), pt=np.array([p[0] for p in poses]), way=np.array([p[1][:3, 3] for p in poses], np.float32), image=np.array([p[2] for p in poses]))
print(len(keys), sum(count))
