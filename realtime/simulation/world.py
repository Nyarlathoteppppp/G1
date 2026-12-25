"""World description used for both the ray-cast sensors and the MuJoCo contacts, plus ready-made scenes."""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from realtime import _core

WALL_A, WALL_B = (0.72, 0.70, 0.66), (0.62, 0.61, 0.58)


@dataclass
class Item:
    shape: str                      # box | cylinder
    center: tuple
    size: tuple                     # box: full edge lengths, cylinder: (radius, height)
    color_a: tuple = (0.6, 0.6, 0.6)
    color_b: tuple = (0.5, 0.5, 0.5)
    checker: float = 0.5
    noise: float = 0.15
    yaw: float = 0.0
    label: str = ""
    solid: bool = True              # takes part in contacts
    seen: bool = True               # False: all sensors look through it, like glass


@dataclass
class Walker:
    """Pedestrian on a fixed route. `reactive` pedestrians stop when the robot is right in front of them."""
    route: list
    speed: float = 1.0
    start: float = 0.0              # simulated time at which it begins to move [s]
    loop: bool = False
    reactive: bool = False
    radius: float = 0.22
    height: float = 1.70
    s: float = 0.0

    def __post_init__(self):
        r = np.asarray(self.route, float)
        if self.loop:
            r = np.vstack([r, r[:1]])
        self._r = r
        self._l = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(r, axis=0), axis=1))])

    def advance(self, dt: float, now: float, robot: np.ndarray) -> None:
        if now < self.start:
            return
        if self.reactive:
            p, v = self.position(), self.velocity(now)
            d = robot - p
            n = np.linalg.norm(d)
            if n < 0.9 and np.dot(d, v) > 0.3 * n * np.linalg.norm(v):
                return
        self.s += self.speed * dt
        if self.loop:
            self.s %= self._l[-1]

    def position(self) -> np.ndarray:
        return np.array([np.interp(self.s, self._l, self._r[:, k]) for k in (0, 1)])

    def velocity(self, now: float) -> np.ndarray:
        if now < self.start or (not self.loop and self.s >= self._l[-1]):
            return np.zeros(2)
        k = min(int(np.searchsorted(self._l, self.s, "right")) - 1, len(self._r) - 2)
        d = self._r[k + 1] - self._r[k]
        return self.speed * d / np.linalg.norm(d)


@dataclass
class World:
    items: list = field(default_factory=list)
    walkers: list = field(default_factory=list)
    start: tuple = (0.0, 0.0, 0.0)
    goal: tuple | None = None
    target: str = ""                # label of the object to look for
    no_go: list = field(default_factory=list)      # what an operator would close, because no sensor shows it: (name, points)
    name: str = ""

    # ---- construction -------------------------------------------------------------------------
    def box(self, x0, y0, z0, x1, y1, z1, **kw) -> "World":
        self.items.append(Item("box", ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0), **kw))
        return self

    def cylinder(self, x, y, z0, radius, height, **kw) -> "World":
        self.items.append(Item("cylinder", (x, y, z0 + height / 2), (radius, height), **kw))
        return self

    def wall(self, x0, y0, x1, y1, h=2.7, t=0.12, **kw) -> "World":
        """Wall along one axis; pass the end points of its centre line."""
        k = {"color_a": WALL_A, "color_b": WALL_B, "checker": 0.9, "label": "wall", **kw}
        return self.box(min(x0, x1) - t / 2, min(y0, y1) - t / 2, 0, max(x0, x1) + t / 2, max(y0, y1) + t / 2, h, **k)

    def floor(self, x0, y0, x1, y1, **kw) -> "World":
        k = {"color_a": (0.45, 0.40, 0.34), "color_b": (0.55, 0.50, 0.43), "checker": 0.6, "label": "floor", **kw}
        return self.box(x0, y0, -0.10, x1, y1, 0.0, **k)

    # ---- consumers ----------------------------------------------------------------------------
    def scene(self) -> tuple[_core.Scene, list[int]]:
        s = _core.Scene()
        for i, o in enumerate(self.items):
            if not o.seen:
                continue
            c, sn = np.cos(o.yaw), np.sin(o.yaw)
            R = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]], np.float32)
            if o.shape == "box":
                s.add_box(o.center, o.size, R, o.color_a, o.color_b, o.checker, o.noise, i)
            else:
                s.add_cylinder(o.center, o.size[0], o.size[1], o.color_a, o.color_b, o.checker, o.noise, i)
        ids = [s.add_cylinder((*w.position(), w.height / 2), w.radius, w.height, (0.15, 0.25, 0.65), (0.75, 0.70, 0.20), 0.45, 0.1,
                              1000 + k, True) for k, w in enumerate(self.walkers)]
        return s, ids

    def add_to_spec(self, spec) -> None:
        """Adds the solid items to a MuJoCo specification; pedestrians become mocap bodies."""
        import mujoco

        for i, o in enumerate(self.items):
            if not o.solid:
                continue
            box = o.shape == "box"
            spec.worldbody.add_geom(name=f"item_{i}", type=mujoco.mjtGeom.mjGEOM_BOX if box else mujoco.mjtGeom.mjGEOM_CYLINDER,
                                    size=[o.size[0] / 2, o.size[1] / 2, o.size[2] / 2] if box else [o.size[0], o.size[1] / 2, 0],
                                    pos=list(o.center), quat=[np.cos(o.yaw / 2), 0, 0, np.sin(o.yaw / 2)], contype=1, conaffinity=1)
        for k, w in enumerate(self.walkers):
            b = spec.worldbody.add_body(name=f"walker_{k}", mocap=True, pos=[*w.position(), w.height / 2])
            b.add_geom(name=f"walker_geom_{k}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[w.radius, w.height / 2, 0], contype=1, conaffinity=1)

    def floor_height(self, x: float, y: float) -> float:
        """Height of the ground the robot would stand on; 0 except in pits and beside the floor."""
        tops = [o.center[2] + o.size[2] / 2 for o in self.items if o.shape == "box" and abs(x - o.center[0]) <= o.size[0] / 2 and abs(y - o.center[1]) <= o.size[1] / 2]
        return max((z for z in tops if z < 0.05), default=-np.inf)

    def clearance(self, p: np.ndarray, z_max: float = 1.4) -> float:
        """Distance from a point on the floor to the closest static obstacle that the robot could hit."""
        best = np.inf
        for o in self.items:
            z0 = o.center[2] - (o.size[2] if o.shape == "box" else o.size[1]) / 2
            z1 = o.center[2] + (o.size[2] if o.shape == "box" else o.size[1]) / 2
            if z1 < 0.05 or z0 > z_max:
                continue
            d = np.asarray(p[:2], float) - np.asarray(o.center[:2])
            if o.shape == "cylinder":
                best = min(best, float(np.linalg.norm(d)) - o.size[0])
                continue
            c, s = np.cos(o.yaw), np.sin(o.yaw)
            q = np.abs([c * d[0] + s * d[1], -s * d[0] + c * d[1]]) - np.array([o.size[0], o.size[1]]) / 2
            best = min(best, float(np.linalg.norm(np.maximum(q, 0)) + min(max(q[0], q[1]), 0.0)))
        return best


def _furniture(w: World) -> World:
    # Table: thin top and legs, the classic trap for planar obstacle maps.
    def table(x, y, lx, ly, h=0.74):
        k = {"color_a": (0.50, 0.33, 0.18), "color_b": (0.44, 0.29, 0.16), "checker": 0.3, "label": "table"}
        w.box(x - lx / 2, y - ly / 2, h - 0.04, x + lx / 2, y + ly / 2, h, **k)
        for sx in (-1, 1):
            for sy in (-1, 1):
                cx, cy = x + sx * (lx / 2 - 0.05), y + sy * (ly / 2 - 0.05)
                w.box(cx - 0.03, cy - 0.03, 0, cx + 0.03, cy + 0.03, h - 0.04, **k)

    table(3.0, 2.2, 1.6, 0.8)
    table(8.6, -2.3, 1.4, 0.8)
    w.box(5.0, -3.3, 0, 6.6, -2.9, 1.8, color_a=(0.30, 0.42, 0.50), color_b=(0.70, 0.30, 0.25), checker=0.28, label="shelf")
    w.box(1.2, -3.2, 0, 2.6, -2.5, 0.45, color_a=(0.25, 0.30, 0.45), color_b=(0.30, 0.36, 0.52), checker=0.7, label="sofa")
    w.cylinder(6.0, 2.6, 0, 0.18, 0.55, color_a=(0.20, 0.45, 0.22), color_b=(0.16, 0.36, 0.18), label="plant")
    return w


def office(target: str = "extinguisher") -> World:
    """Four rooms around a corridor, 14 x 7 m. The goal is not visible from the start."""
    w = World(name="office", start=(0.0, 0.0, 0.0), goal=(11.3, 2.4, None), target=target)
    w.floor(-1.6, -3.6, 13.0, 3.6)
    w.wall(-1.6, -3.6, 13.0, -3.6).wall(-1.6, 3.6, 13.0, 3.6).wall(-1.6, -3.6, -1.6, 3.6).wall(13.0, -3.6, 13.0, 3.6)
    # Upper rooms (y > 1) and lower rooms (y < -1) with door openings of 0.95 m.
    w.wall(-1.6, 1.0, 1.2, 1.0).wall(2.15, 1.0, 9.4, 1.0).wall(10.35, 1.0, 13.0, 1.0)
    w.wall(-1.6, -1.1, 3.4, -1.1).wall(4.35, -1.1, 7.0, -1.1).wall(7.95, -1.1, 13.0, -1.1)
    w.wall(7.3, 1.0, 7.3, 3.6).wall(3.9, -3.6, 3.9, -1.1)
    _furniture(w)
    w.box(6.1, -0.05, 0, 6.5, 0.35, 0.9, color_a=(0.62, 0.48, 0.30), color_b=(0.55, 0.42, 0.26), checker=0.3, label="carton")
    w.cylinder(12.4, 2.9, 0.25, 0.09, 0.55, color_a=(0.85, 0.06, 0.05), color_b=(0.80, 0.05, 0.05), checker=0, noise=0.03, label="extinguisher")
    return w


def crossing() -> World:
    """Open hall with pedestrians on collision courses."""
    w = World(name="crossing", start=(0.0, 0.0, 0.0), goal=(10.0, 0.0, None))
    w.floor(-2.0, -5.0, 12.0, 5.0)
    w.wall(-2, -5, 12, -5).wall(-2, 5, 12, 5).wall(-2, -5, -2, 5).wall(12, -5, 12, 5)
    for x, y in ((3.0, 3.2), (3.0, -3.2), (7.0, 3.2), (7.0, -3.2)):
        w.cylinder(x, y, 0, 0.25, 2.7, color_a=(0.7, 0.68, 0.62), color_b=(0.55, 0.53, 0.5), label="pillar")
    w.walkers = [Walker([(4.0, -4.2), (4.0, 4.2)], speed=1.0, start=4.5, loop=True),
                 Walker([(10.5, 0.3), (-1.0, 0.3), (-1.0, -3.8), (10.5, -3.8)], speed=0.9, start=6.0, loop=True, reactive=True),
                 Walker([(7.6, 4.2), (7.6, -4.2)], speed=1.2, start=11.0, loop=True)]
    return w


def ledge() -> World:
    """Platform with a missing guard rail: the straight line to the goal crosses a 0.35 m drop."""
    w = World(name="ledge", start=(0.0, 0.0, 0.0), goal=(8.0, 0.0, None))
    k = {"color_a": (0.45, 0.42, 0.38), "color_b": (0.53, 0.50, 0.45), "checker": 0.6, "label": "floor"}
    w.box(-2, -4, -0.6, 3.4, 4, 0, **k).box(3.4, 1.4, -0.6, 5.4, 4, 0, **k).box(5.4, -4, -0.6, 10.5, 4, 0, **k)
    w.box(3.4, -4, -0.6, 5.4, 1.4, -0.35, color_a=(0.28, 0.30, 0.34), color_b=(0.33, 0.35, 0.40), checker=0.5, label="pit")
    w.wall(-2, -4, 10.5, -4).wall(-2, 4, 10.5, 4).wall(-2, -4, -2, 4).wall(10.5, -4, 10.5, 4)
    w.box(7.0, -2.6, 0, 7.8, -2.0, 1.1, color_a=(0.5, 0.35, 0.2), color_b=(0.45, 0.3, 0.2), label="crate")
    return w


def corridor() -> World:
    """Long corridor with blank walls and no end in sight: LiDAR cannot observe the motion along it."""
    w = World(name="corridor", start=(0.0, 0.0, 0.0), goal=(20.0, 0.0, None))
    w.floor(-48, -1.2, 72, 1.2)
    w.wall(-48, -1.26, 72, -1.26).wall(-48, 1.26, 72, 1.26)
    w.box(-48, -1.3, 2.7, 72, 1.3, 2.8, color_a=WALL_A, color_b=WALL_B, checker=0.9, label="ceiling")
    return w


def glass() -> World:
    """Hall that is divided by a glass wall, with a passage at one end. The straight way to the goal leads into the glass."""
    w = World(name="glass", start=(0.0, 0.0, 0.0), goal=(7.5, -1.0, None), no_go=[("glass wall", [(4.0, -3.5), (4.0, 1.6)])])
    w.floor(-2.0, -3.5, 9.5, 3.5)
    w.wall(-2, -3.5, 9.5, -3.5).wall(-2, 3.5, 9.5, 3.5).wall(-2, -3.5, -2, 3.5).wall(9.5, -3.5, 9.5, 3.5)
    w.wall(4.0, -3.5, 4.0, 1.6, t=0.03, label="glass", seen=False)
    w.box(1.0, 2.6, 0, 2.2, 3.2, 0.9, color_a=(0.5, 0.35, 0.2), color_b=(0.45, 0.3, 0.2), label="crate")
    w.box(6.6, 1.2, 0, 7.2, 1.8, 1.6, color_a=(0.30, 0.42, 0.50), color_b=(0.70, 0.30, 0.25), checker=0.28, label="shelf")
    return w


SCENES = {"office": office, "crossing": crossing, "ledge": ledge, "corridor": corridor, "glass": glass}
