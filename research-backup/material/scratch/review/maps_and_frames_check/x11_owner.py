"""Finding 11: owner numbers of what was seen since the last keyframe, after storing and joining; and what a later loop correction does to it."""
import sys, os
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from scipy.spatial import cKDTree
from realtime.runtime.stored import COLOR
packets, truth = room_run(); r2, truth2 = cached("room_r2", None)
cfg = g1.core_config()
for cut in (45, 100, 141):
    m = MapServer(cfg)
    for p in packets[:cut]: m.on_packet(p)
    K = len(m.backend.keyframes); c = m.color.extract(); share = float((c["owner"] == K).mean())
    m.new_session()                                                    # dropout: the map is put aside as it is
    old = m.stored[0]
    for p in shifted(r2, 2.0, np.eye(4), 100.0)[:60]: m.on_packet(p)
    W1 = truth[round(packets[cut - 1].t, 3)] @ inv(packets[cut - 1].T_odom_imu); W2 = truth2[round(r2[59].t, 3)] @ inv(r2[59].T_odom_imu)
    old_xyz = old.color.extract()["xyz"][old.color.extract()["owner"] == K].copy()
    m.join(old, inv(W1) @ W2)                                          # recognised, exact pose
    b = m.backend; c = m.color.extract(); nxt = b.current_id
    mine = c["owner"] == nxt
    print(f"cut {cut}: stored map with {K} keyframes; {share:.1%} of its voxels carry the number of a keyframe it does not have; after the join {int(mine.sum())} voxels ({mine.mean():.1%}) carry {nxt}, the number of the robot's NEXT keyframe")
    # what a loop closure returns: old map fixed, robot and its keyframes corrected by C
    C = make(rot("z", 0.01), [0.08, 0.02, 0.0])
    corr = [C if k.session == b.session else np.eye(4) for k in b.keyframes] + [C]
    before = c["xyz"][mine].copy()
    m.color.reanchor(corr)
    after = m.color.extract()["xyz"]
    d, _ = cKDTree(after).query(old_xyz)
    moved = np.linalg.norm(transform(C, before) - before, axis=1)
    print(f"   after a correction of the robot by 8 cm: these places of the old map move {np.median(moved):.3f} m (median); {float((d > 0.02).mean()):.0%} of the {len(old_xyz)} old places have no voxel within 2 cm any more")
