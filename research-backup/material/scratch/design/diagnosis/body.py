"""Response model of encounters.Body without sway, vectorised over many command sequences."""
import numpy as np

GAIN_FWD = np.array([0.98, 0.77, 1.08]); TAU = np.array([0.33, 0.33, 0.06]); ACC = np.array([0.85, 0.6, 8.0])
SLEW = np.array([0.8, 0.8, 2.0])


def gate_slew(prev, cmd, dt):
    """Slew limit of the safety gate, vectorised. Slowing down is not delayed."""
    a = SLEW * dt
    up = (np.abs(cmd) > np.abs(prev)) | (cmd * prev < 0)
    same = cmd * prev >= 0
    lim = np.where(same, prev + np.clip(cmd - prev, -a, a), np.clip(cmd, -a, a))
    return np.where(up, lim, cmd)


def simulate(q0, v0, last_sent, commands, dt=0.02, delay=0.07, slew=True, gain=True):
    """commands: (M, N, 3) wanted command per step of dt, as decided by the planner at t=0,dt,...
    They reach the legs `delay` later; until then the last sent command goes on. Returns poses (M, N, 3), velocities."""
    M, N, _ = commands.shape
    q = np.repeat(np.asarray(q0, float)[None], M, 0); v = np.repeat(np.asarray(v0, float)[None], M, 0)
    prev = np.repeat(np.asarray(last_sent, float)[None], M, 0)
    k = int(round(delay / dt)); Q = np.empty((M, N, 3)); V = np.empty((M, N, 3)); f = 1 - np.exp(-dt / TAU)
    for n in range(N):
        if n >= k:
            c = commands[:, n - k]
            prev = gate_slew(prev, c, dt) if slew else c
        g = np.where(np.arange(3) == 0, np.where(prev > 0, 0.98, 0.90), GAIN_FWD) if gain else 1.0
        d = (prev * g - v) * f
        v = v + np.clip(d, -ACC * dt, ACC * dt)
        a = q[:, 2]; c_, s_ = np.cos(a), np.sin(a)
        q = q + dt * np.column_stack([c_ * v[:, 0] - s_ * v[:, 1], s_ * v[:, 0] + c_ * v[:, 1], v[:, 2]])
        Q[:, n], V[:, n] = q, v
    return Q, V
