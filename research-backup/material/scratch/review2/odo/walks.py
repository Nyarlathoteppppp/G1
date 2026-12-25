"""Synthetic walks with a prescribed speed and turning rate over time. Sensors like in realtime/simulation/synthetic.py."""
import numpy as np
from scipy.spatial.transform import Rotation
from realtime.config import g1
from realtime.simulation.sensors import ImuModel, Mid360
from realtime.simulation.synthetic import GRAVITY, SyntheticRun, _Track
from realtime.simulation.world import World


def room():
    return World(name="room").floor(-8, -7, 8, 7).wall(-6, -5, 6, -5).wall(-6, 5, 6, 5).wall(-6, -5, -6, 5).wall(6, -5, 6, 5).box(2, 1, 0, 2.8, 2, 1.2).box(-4, -3, 0, -3, -2.2, 1.8)


def walk2(world, seconds, speed, turn, start=(0.0, 0.0), yaw=0.0, seed=1, step_rate=1.8, points=20000, smooth=0.15):
    """speed(t) [m/s], turn(t) [rad/s]: functions of the time, smoothed over `smooth` seconds like the reaction of a robot."""
    rng, dt = np.random.default_rng(seed), 1e-3
    t = np.arange(-1, int(seconds / dt)) * dt
    k = np.exp(-np.arange(0, 6 * smooth, dt) / smooth); k /= k.sum()
    k = np.convolve(k, np.ones(60) / 60)                      # and without steps in the acceleration
    v = np.convolve(np.array([speed(x) for x in t]), k)[:len(t)]
    w = np.convolve(np.array([turn(x) for x in t]), k)[:len(t)]
    heading = yaw + np.cumsum(w) * dt
    x, y = start[0] + np.cumsum(v * np.cos(heading)) * dt, start[1] + np.cumsum(v * np.sin(heading)) * dt
    a = np.clip((np.abs(v) + 0.5 * np.abs(w)) / 0.3, 0, 1)     # gait only while it moves
    a = np.convolve(a, np.ones(200) / 200)[:len(t)]
    p_ = np.pi * step_rate * t
    side = 0.02 * a * np.sin(p_)
    p = np.column_stack([x - side * np.sin(heading), y + side * np.cos(heading), 0.75 + 0.015 * a * np.sin(2 * p_)])
    R = Rotation.from_euler("zyx", np.column_stack([heading + 0.05 * a * np.sin(p_), 0.02 * a * np.sin(2 * p_ + 1), 0.02 * a * np.sin(p_ + 0.5)]))
    X = np.asarray(g1.T_BODY_IMU)
    Ri = (R * Rotation.from_matrix(X[:3, :3])).as_matrix()
    pi = p + R.apply(X[:3, 3])
    acc = (pi[2:] - 2 * pi[1:-1] + pi[:-2]) / dt ** 2
    rate = (Rotation.from_matrix(Ri[:-1]).inv() * Rotation.from_matrix(Ri[1:])).as_rotvec() / dt
    force = np.einsum("nji,nj->ni", Ri[1:-1], acc + [0, 0, GRAVITY])
    raw = np.column_stack([rate[1:], force])
    imu = ImuModel(rng)
    n = len(raw) // 5
    rows = np.array([np.r_[t[1 + 5 * i] + 2 * dt, imu.measure(raw[5 * i:5 * i + 5].mean(0))] for i in range(n)])
    scene, _ = world.scene()
    track, lidar = _Track(t[0], dt, Ri, pi), Mid360(rng, points=points)
    scans, truth = [], []
    for te in np.arange(0.9, seconds - 0.05, lidar.period):
        scans.append(lidar.scan(scene, track, te))
        i = int(round((te - t[0]) / dt))
        T = np.eye(4); T[:3, :3], T[:3, 3] = Ri[i], pi[i]
        truth.append(T)
    return SyntheticRun(rows, scans, truth, None, scene, track)
