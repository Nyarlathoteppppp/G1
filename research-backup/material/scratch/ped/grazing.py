"""grazing.py [EDGE]: how well is somebody tracked whose way ends at the edge of the shadow of a pillar? The robot at the origin walks slowly
sideways, so that the shadow moves. EDGE: how far his middle is still beyond the edge when he turns round [m]."""
import sys, numpy as np
import realtime.tests.test_people as T
from realtime import _core
from realtime.config import g1
from realtime.simulation.sensors import Mid360
from realtime.simulation.world import Walker
def watch(world, seconds, seed, velocity):
    """Like in the tests, but the robot moves along at a steady pace."""
    base = np.eye(4); base[2, 3] = 0.75; base = base @ np.asarray(g1.T_BODY_IMU)
    lidar, local = Mid360(np.random.default_rng(seed)), _core.LocalMap(g1.core_config().local_map)
    scene, ids = world.scene(); local.assume_free(0.0, 0.0, 1.0, 0.0)
    for k in range(1, int(round(seconds / lidar.period))):
        t = k * lidar.period; foot = np.array([*(np.array(velocity) * t), 0.0]); T_ = base.copy(); T_[:3, 3] += foot
        for i, w in zip(ids, world.walkers):
            w.advance(lidar.period, t, foot[:2]); scene.move(i, (*w.position(), w.height / 2), np.eye(3, dtype=np.float32))
        still = T._Track(-1.0, 100.0, np.repeat(T_[None, :3, :3], 3, 0), np.repeat(T_[None, :3, 3], 3, 0))
        origin = (T_ @ np.asarray(g1.T_IMU_LIDAR))[:3, 3]
        xyz = lidar.scan(scene, still, t).xyz @ (T_[:3, :3] @ np.asarray(g1.T_IMU_LIDAR)[:3, :3]).T + origin
        local.update(t, xyz.astype(np.float32), origin, foot)
        yield t, local, np.array([w.position() for w in world.walkers]), np.array([w.velocity(t) for w in world.walkers])
def run(edge, turn, seed, speed=1.2, x=0.9, velocity=(0.0, 0.0), show=False, pillar=-1.7):
    t0 = 0.5 + (3.0 - turn) / speed; eye = np.array(velocity) * t0
    d = np.array([x, turn]) - eye; a = np.arctan2(d[1], d[0]) - np.arcsin(edge / np.linalg.norm(d))      # direction of the edge of the shadow
    n = np.array([np.sin(a), -np.cos(a)]); s = (pillar - eye[1]) / np.sin(a); c = eye + s * np.array([np.cos(a), np.sin(a)]) + 0.25 * n * (1 if n[0] < 0 else -1)
    w = T.hall(Walker([(x, 3.0), (x, turn)], speed=speed, start=0.5, loop=True)); w.cylinder(*c, 0.0, 0.25, 2.5); out = []
    for t, local, p, v in watch(w, t0 + 1.8, seed, velocity):
        if t < 1.5: continue
        k = T.nearest(local, p[0])
        if k is None or np.linalg.norm(k.position - p[0]) > 0.9: out.append([t - t0, *[np.nan] * 5]); continue
        out.append([t - t0, *(k.position - p[0]), *(k.velocity - v[0]), np.sqrt(k.covariance[2, 2])])
        if show and abs(t - t0) < 1.3: print(f"{t-t0:5.2f} person ({p[0][0]:.2f},{p[0][1]:5.2f}) pos err {k.position[0]-p[0][0]:5.2f} {k.position[1]-p[0][1]:5.2f} v ({k.velocity[0]:5.2f},{k.velocity[1]:5.2f}) true {v[0][1]:4.1f} sigma {np.sqrt(k.covariance[2,2]):.2f} hits {k.hits} r {k.radius:.2f}")
    return np.array(out)
if __name__ == "__main__":
    if len(sys.argv) > 1: run(float(sys.argv[1]), -2.7, 0, velocity=(0.1, 0.0), show=True); sys.exit()
    for v in ((0.0, 0.0), (0.1, 0.0)):
        for edge in (0.2, 0.12, 0.06, 0.0, -0.06):
            e = np.concatenate([run(edge, turn, s, velocity=v) for s in range(2) for turn in (-2.7, -3.2)]); a, b = e[(e[:, 0] > -1.2) & (e[:, 0] < 0)], e[(e[:, 0] > 0.35) & (e[:, 0] < 1.2)]
            f = lambda m: f"lost {np.isnan(m[:,1]).sum():2d} vx err mean {np.nanmean(m[:,3]):5.2f} worst {np.nanmax(np.abs(m[:,3])):.2f} x err worst {np.nanmax(np.abs(m[:,1])):.2f}"
            print(f"robot {v[0]} m/s, middle {edge:5.2f} beyond the edge: going {f(a)} | coming back {f(b)}", flush=True)
