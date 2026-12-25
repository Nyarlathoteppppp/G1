"""The fused map of the public recording as it is every two seconds, block by block, with the default voxel of 5 cm.   grow.py OUT [STOP]"""
import pickle, sys, time
import cv2, numpy as np
from realtime.benchmarks import fusion_grandtour as F
from realtime.sensors.grandtour import GrandTourMission
from realtime.visualization.render import linear_to_srgb8
out, stop = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 3500
m = GrandTourMission("/home/user/data/grandtour/2024-11-11-16-14-23")
run = F.FusionRun(m, "hdr_front", F.color_config([f"voxel={sys.argv[3]}"] if len(sys.argv) > 3 else []), holdout=0)
frame, last, shots, poses, version, t0 = run.frame, -1e9, [], [], 0, time.time()

def offer(k):                                              # the same rate as in the running system: one picture every 0.4 s
    global last
    if run.stamps[k] - last >= 0.4:
        last = run.stamps[k]; frame(k)

run.frame = offer
for i, scan in enumerate(m.scans(0, stop)):
    if run.step(scan):
        poses.append((scan.t_end, np.asarray(run.lio.state_at(scan.t_end)[0]).copy(), run.k_img))
        if len(poses) % 20 == 0:
            keys = np.asarray(run.map.changed_blocks(version)); blocks = {}
            for k in keys:
                d = run.map.extract_block(int(k), 2)
                blocks[int(k)] = (np.asarray(d["xyz"], np.float32).copy(), linear_to_srgb8(np.asarray(d["rgb"])), np.minimum(np.asarray(d["views"]), 255).astype(np.uint8))
            version = run.map.version if hasattr(run.map, "version") else version
            shots.append((scan.t_end, len(poses) - 1, blocks))
            if len(shots) % 20 == 0:
                print(len(poses), len(run.map), len(keys), sum(len(b[0]) for b in blocks.values()), round(time.time() - t0), "s", flush=True)
print(run.fuse and len(run.fuse), "pictures fused", len(run.map), "voxels", flush=True)
pickle.dump(dict(shots=shots, poses=poses, stamps=run.stamps), open(out, "wb"), protocol=5)
