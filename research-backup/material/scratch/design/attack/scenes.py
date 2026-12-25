"""Situations for the attack. The robot may walk from t = 6.2 s on; x along the way, y to the left. All sizes in metres, seconds."""
import numpy as np
from lab import Room, Script, Beside
FAR = 60.0

class When:
    """Stands at `a` until the robot has come within `trigger` metres (or x passes `at_x`), then walks through the points at `speed`."""
    radius = 0.22
    def __init__(self, points, speed, trigger=None, at_x=None):
        self.r, self.speed, self.trigger, self.at_x, self.s, self.go = np.array(points, float), speed, trigger, at_x, 0.0, False
        self.l = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(self.r, axis=0), axis=1))])
    def advance(self, dt, now, robot):
        if not self.go: self.go = (self.trigger is not None and np.linalg.norm(robot[:2] - self.position()) < self.trigger) or (self.at_x is not None and robot[0] > self.at_x)
        elif self.s < self.l[-1]: self.s = min(self.l[-1], self.s + self.speed * dt)
    def position(self): return np.array([np.interp(self.s, self.l, self.r[:, k]) for k in (0, 1)])
    def velocity(self, now):
        if not self.go or self.s >= self.l[-1]: return np.zeros(2)
        k = int(np.searchsorted(self.l, self.s, "right")) - 1; d = self.r[k + 1] - self.r[k]
        return self.speed * d / np.linalg.norm(d)

def corridor(width, y, speed=1.0, phase=0.0, x0=9.0):
    return dict(hall=Room((-8, -width / 2, 14, width / 2)), people=[Script((6.0 + phase, x0, y), (6.0 + phase + (x0 + 7) / speed, -7, y))], start=(0, 0, 0), goal=(10, 0))

def overtake(width, y, speed=1.2, phase=0.0, d=5.0):
    return dict(hall=Room((-8, -width / 2, 14, width / 2)), people=[Script((6.0 + phase, -d, y), (6.0 + phase + (d + 13) / speed, 13, y))], start=(0, 0, 0), goal=(10, 0))

def slow_ahead(width, y, speed=0.3, d=2.0, phase=0.0):
    return dict(hall=Room((-8, -width / 2, 16, width / 2)), people=[Script((6.0 + phase, d, y), (6.0 + phase + 12 / speed, d + 12, y))], start=(0, 0, 0), goal=(10, 0))

def beside(width, side, ahead=0.0):
    return dict(hall=Room((-8, -width / 2, 14, width / 2)), people=[Beside(ahead, side)], start=(0, 0, 0), goal=(10, 0))

def door(opening, speed=1.0, phase=0.0, y=0.0, x_wall=4.0, d0=9.0):
    h = opening / 2
    walls = [(x_wall - .06, -4, x_wall + .06, -h), (x_wall - .06, h, x_wall + .06, 4)]
    return dict(hall=Room((-3, -4, 12, 4), walls=walls), people=[Script((6.0 + phase, d0, y), (6.0 + phase + (d0 + 2.5) / speed, -2.5, y))], start=(0, 0, 0), goal=(9, 0))

def abreast(spacing, n=3, speed=1.0, phase=0.0, y=0.0, d=10.0, half=5.0):
    ys = [y + (k - (n - 1) / 2) * spacing for k in range(n)]
    return dict(hall=Room((-8, -half, 14, half)), people=[Script((6.0 + phase, d, v), (6.0 + phase + (d + 7) / speed, -7, v)) for v in ys], start=(0, 0, 0), goal=(10, 0))

def starts(x, y, to, trigger, speed=1.0, half=5.0):
    return dict(hall=Room((-2, -half, 12, half)), people=[When([(x, y), to], speed, trigger)], start=(0, 0, 0), goal=(9, 0))

def on_line(goal, x_line, speed=1.0, half=4.0, phase=0.0, turns=6, yaw=None):
    """Somebody walks to and fro along x = x_line; the goal lies on or near that line."""
    leg = 2 * half / speed; pts = [(6.0 + phase + k * leg, x_line, half * (-1) ** (k + 1)) for k in range(turns)]
    return dict(hall=Room((-2, -5, 12, 5)), people=[Script(*pts)], start=(0, 0, 0), goal=goal, **({} if yaw is None else {"yaw": yaw}))

def turns(L, tp, x=4.0, speed=1.0, yaw=None):
    """Somebody crosses the way of the robot along x at time tp (y = 0), turns round L metres further on and comes back."""
    return dict(hall=Room((-2, -6, 12, 6)), people=[Script((tp - 5 / speed, x, 5.0), (tp + L / speed, x, -L), (tp + (2 * L + 5) / speed, x, 5.0))], start=(0, 0, 0), goal=(9, 0))
