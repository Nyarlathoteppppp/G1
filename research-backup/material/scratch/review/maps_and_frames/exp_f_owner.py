"""F: voxels and things of the open keyframe of a stored map get the number of the next keyframe of the running session."""
import shutil, sys, os
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
r2, truth2 = cached("room_r2", None)
work = Path(HERE) / "f"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
for cut in (len(packets), 125, 115, 45):
    m = feed(MapServer(cfg), packets[:cut]); m.save("office")
    K = len(m.backend.keyframes); own = m.color.extract()["owner"]
    print(f"stored after {cut} scans: {K} keyframes, {len(own)} voxels, {(own >= K).sum()} of them ({(own >= K).mean():.1%}) belong to the keyframe that was never closed (owner {K}), {len(m.backend._parts)} scans in it")
m = feed(MapServer(cfg), packets[:125]); m.save("office"); K = len(m.backend.keyframes)
s = MapServer.load(cfg, "office")
st = s.stored[0]
T_right = truth[round(packets[-1].t, 3)] @ inv(packets[-1].T_odom_imu)      # office odometry -> world
W2 = truth2[round(r2[-1].t, 3)] @ inv(r2[-1].T_odom_imu)
for p in r2[:70]: s.on_packet(p)
s.join(st, inv(T_right) @ W2)
n = len(s.backend.keyframes) - K
print(f"joined: stored keyframes are now {n}..{n + K - 1}; the next keyframe of the robot will be {s.backend.current_id}")
c = s.color.extract(); wrong = c["owner"] == n + K
print("voxels that already belong to it although no scan has been added since:", int(wrong.sum()))
marked = c["xyz"][wrong]
for p in r2[70:]: s.on_packet(p)
print("keyframe", n + K, "is a keyframe of session", s.backend.keyframes[n + K].session, "(running session:", s.backend.session, ")")
# a loop closure that takes 0.25 m off the way after the join
ks = s.backend.keyframes; last = ks[s.backend._newest]
corr = [np.eye(4)] * (len(ks) + 1)
for k in ks[n + K:]: corr[k.id] = make(None, [0.0, 0.25 * (k.id - (n + K) + 1) / (len(ks) - (n + K)), 0.0])
corr[-1] = make(None, [0.0, 0.25, 0.0])
print("a correction bends the way after the join; keyframe", n + K, "gets", round(corr[n + K][1, 3], 3), "m, all keyframes of the stored map 0")
from scipy.spatial import cKDTree
for k, T in zip(ks, corr): k.T_map_imu = T @ k.T_map_imu
before = s.color.extract()
s.apply_corrections(corr)
after = s.color.extract()
d = cKDTree(after["xyz"]).query(marked)[0]
print("voxels of the stored map that were at", len(marked), "places: now without a voxel within 2 cm:", int((d > 0.02).sum()))
