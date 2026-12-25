"""Finding 4: stored map without upright structure within 25 m of its keyframes; and the same with one person standing 3 m beside the robot."""
import sys, os, shutil, traceback, resource
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
resource.setrlimit(resource.RLIMIT_AS, (4 << 30, 4 << 30))
ps, truth = cached("hall", None)
cfg = g1.core_config()
from realtime.mapping.backend import _level
def with_person(ps, where):
    out = []
    a, z = np.meshgrid(np.linspace(0, 2 * np.pi, 12, endpoint=False), np.arange(0.1, 1.7, 0.1))
    body = np.column_stack([where[0] + 0.2 * np.cos(a.ravel()), where[1] + 0.2 * np.sin(a.ravel()), z.ravel()])
    for p in ps:
        q = ScanPacket.read(p.buffer())
        T = truth[round(p.t, 3)]                                   # world <- imu
        q.points = np.vstack([p.points, transform(inv(T), body).astype(np.float32)]).astype(np.float32)
        out.append(q)
    return out
def upright(b):
    return [len(b._structure(transform(_level(k.T_map_imu), k.points()), b._ground_height(transform(_level(k.T_map_imu), k.points())))) for k in b.keyframes]
for name, data in (("empty hall", ps), ("one person stands 3 m from the start", with_person(ps, (-2.0, 3.0)))):
    m = MapServer(cfg)
    for p in data: m.on_packet(p); m.background(p.t)
    print(f"{name}: {len(m.backend.keyframes)} keyframes, upright points in them {upright(m.backend)}")
    k = -1
    try:
        for k, p in enumerate(shifted(data[20:], 2.0, np.eye(4), 100.0)):
            m.on_packet(p); m.background(1000 + 0.5 * k)
        print("   odometry restarted: no error; localised", m.joined, [(o.searches, o.refused) for o in m.stored])
    except Exception as e:
        f = traceback.extract_tb(e.__traceback__)
        print(f"   odometry restarted: the mapping loop ends at scan {k + 1}: {type(e).__name__}: {str(e)[:80]} at", " < ".join(f"{os.path.basename(x.filename)}:{x.lineno}" for x in f[::-1][:5]))
