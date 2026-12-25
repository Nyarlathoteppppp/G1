"""What crosses the border between the control process and the mapping process.

The control process owns odometry, the local map, the local planner and the safety gate. The mapping process owns
the coloured map, loop closure, the global grid, global planning and the viewer. The objects below are all they
share. Inside one process (simulation, log replay) they are handed over as they are; between processes `pack` and
`unpack` turn them into one buffer for a shared-memory channel, so both ways run the same code.

    ScanPacket   control -> mapping   every registered scan, complete
    Report       control -> mapping   newest only: what the robot is doing
    Guidance     mapping -> control   newest only: where to go and how the map lies in the odometry frame
    Prediction   mapping -> control   newest only: the way a learned planner would take, if there is one
"""
from __future__ import annotations

import json
import struct
from dataclasses import dataclass, field
from types import SimpleNamespace

import numpy as np

from realtime.geometry import quat_to_matrix
from realtime.mapping.no_go import Area
from realtime.navigation.reanchor import StampedPath


def pack(meta: dict, arrays: dict[str, np.ndarray]) -> np.ndarray:
    """One uint8 buffer: length, JSON header, then the arrays on 8-byte boundaries."""
    layout, at = {}, 0
    items = {k: np.ascontiguousarray(v) for k, v in arrays.items()}
    for k, a in items.items():
        layout[k] = (a.dtype.str, a.shape, at)
        at += (a.nbytes + 7) // 8 * 8
    head = json.dumps({"meta": meta, "arrays": layout}).encode()
    start = (4 + len(head) + 7) // 8 * 8
    out = np.empty(start + at, np.uint8)
    struct.pack_into("<I", out, 0, len(head))
    out[4:4 + len(head)] = np.frombuffer(head, np.uint8)
    for k, a in items.items():
        if a.nbytes:
            o = start + layout[k][2]
            out[o:o + a.nbytes] = a.reshape(-1).view(np.uint8)
    return out


def unpack(buf: np.ndarray) -> tuple[dict, dict[str, np.ndarray]]:
    """Inverse of `pack`. The arrays are views of `buf`."""
    n = struct.unpack_from("<I", buf, 0)[0]
    head = json.loads(bytes(buf[4:4 + n]))
    start = (4 + n + 7) // 8 * 8
    out = {}
    for k, (dtype, shape, at) in head["arrays"].items():
        d = np.dtype(dtype)
        size = int(np.prod(shape)) * d.itemsize
        out[k] = buf[start + at:start + at + size].view(d).reshape(shape)
    return head["meta"], out


@dataclass(frozen=True)
class LocalView:
    """Copy of the local map as it was after one scan. Planners never touch the live map, which the next scan is
    already changing. `config` has at least `cell`."""
    t: float
    state: np.ndarray
    ground: np.ndarray
    esdf: np.ndarray | None              # not sent to the mapping process
    grid_origin: np.ndarray
    config: object
    tracks: list
    blind: np.ndarray = field(default_factory=lambda: np.zeros((0, 2), np.float32))      # where somebody may step out unseen; not sent either

    @classmethod
    def of(cls, t: float, m) -> "LocalView":
        return cls(t, m.state, m.ground, m.esdf, np.array(m.grid_origin), m.config, m.tracks, m.blind_edges)


@dataclass
class ScanPacket:
    t: float                             # end of the scan
    session: float                       # start time of the odometry; another value means another odometry frame
    index: int                           # counts registered scans
    T_odom_imu: np.ndarray
    trajectory: np.ndarray               # rows of Lio.history_after: states since the previous packet
    points: np.ndarray                   # (n, 3) float32, undistorted, IMU frame at t
    moving: np.ndarray                   # int32 indices of points on moving objects
    cleared: np.ndarray                  # (m, 3) int32 voxels of the odometry frame that rays have passed through
    sigma: float                         # position uncertainty of the odometry [m]
    trusted: bool                        # False: the position drifts, nothing may be written into the map
    ground_offset: float                 # ground height relative to the IMU, world vertical [m]
    T_imu_body: np.ndarray               # follows the waist
    local: LocalView

    def buffer(self) -> np.ndarray:
        v = self.local
        tracks = np.array([[t.id, *t.position, *t.velocity, t.radius, t.z_min, t.z_max] for t in v.tracks], float).reshape(-1, 8)
        return pack(
            {"t": self.t, "session": self.session, "index": self.index, "sigma": self.sigma, "trusted": bool(self.trusted), "ground_offset": self.ground_offset,
             "cell": v.config.cell},
            {"T": self.T_odom_imu, "T_imu_body": self.T_imu_body, "trajectory": self.trajectory, "points": self.points.astype(np.float32, copy=False), "moving": self.moving.astype(np.int32, copy=False),
             "cleared": self.cleared.astype(np.int32, copy=False), "state": v.state, "ground": v.ground, "origin": v.grid_origin, "tracks": tracks})

    @classmethod
    def read(cls, buf: np.ndarray) -> "ScanPacket":
        m, a = unpack(buf)
        tracks = [SimpleNamespace(id=int(r[0]), position=r[1:3], velocity=r[3:5], radius=r[5], z_min=r[6], z_max=r[7]) for r in a["tracks"]]
        local = LocalView(m["t"], a["state"], a["ground"], None, a["origin"], SimpleNamespace(cell=m["cell"]), tracks)
        return cls(m["t"], m["session"], m["index"], a["T"], a["trajectory"], a["points"], a["moving"], a["cleared"], m["sigma"], m["trusted"],
                   m["ground_offset"], a["T_imu_body"], local)


@dataclass
class Goal:
    id: int
    position: np.ndarray | None          # map frame, None = still unknown (exploration)
    yaw: float | None = None
    label: str = ""


@dataclass
class Guidance:
    t: float                             # when it was computed
    T_map_odom: np.ndarray
    goal: Goal | None = None
    path: np.ndarray | None = None       # (n, 2) map frame
    exhausted: bool = False              # the search has nowhere left to look
    session: float = 0.0                 # odometry session the transform belongs to
    localised: bool = True               # False: there are stored maps in which the robot has not been recognised yet
    map_t: float = 0.0                   # newest scan in the map
    goal_sigma: float = 0.0              # how well the goal is known from where the robot is [m]
    frame: str = ""                      # name of the map frame ...
    phrase: str = ""                     # ... and of the thing that is being looked for, for a mapping process that takes over
    no_go: list[Area] = field(default_factory=list)      # what an operator has closed, map frame

    def buffer(self) -> np.ndarray:
        g = self.goal
        arrays = {"T": self.T_map_odom} | {f"no_go_{k}": a.points for k, a in enumerate(self.no_go)}
        if self.path is not None:
            arrays["path"] = np.asarray(self.path, float)
        goal = None if g is None else {"id": g.id, "position": None if g.position is None else [float(v) for v in g.position],
                                       "yaw": None if g.yaw is None else float(g.yaw), "label": g.label}
        return pack({"t": self.t, "goal": goal, "exhausted": bool(self.exhausted), "session": self.session, "localised": bool(self.localised),
                     "map_t": self.map_t, "goal_sigma": self.goal_sigma, "frame": self.frame, "phrase": self.phrase, "no_go": [a.name for a in self.no_go]}, arrays)

    @classmethod
    def read(cls, buf: np.ndarray) -> "Guidance":
        m, a = unpack(buf)
        g = m["goal"]
        goal = None if g is None else Goal(g["id"], None if g["position"] is None else np.array(g["position"]), g["yaw"], g["label"])
        return cls(m["t"], a["T"], goal, a.get("path"), m["exhausted"], m["session"], m["localised"], m["map_t"], m["goal_sigma"], m["frame"], m["phrase"],
                   [Area(n, a[f"no_go_{k}"]) for k, n in enumerate(m["no_go"])])


@dataclass
class Prediction:
    session: float                       # odometry session the pose belongs to
    path: StampedPath

    def buffer(self) -> np.ndarray:
        p = self.path
        return pack({"session": self.session, "t_obs": p.t_obs, "source": p.source, "goal_id": p.goal_id, "confidence": p.confidence},
                    {"T": np.asarray(p.T_odom_body, float), "points": np.asarray(p.points_body, float)})

    @classmethod
    def read(cls, buf: np.ndarray) -> "Prediction":
        m, a = unpack(buf)
        return cls(m["session"], StampedPath(m["t_obs"], a["points"], a["T"], m["source"], m["goal_id"], m["confidence"]))


@dataclass
class Report:
    """State of the control process, for the global planner and for the viewer."""
    t: float
    goal_id: int = 0                     # goal the robot is working on, 0 = none
    mode: str = "idle"
    replan: int = 0                      # increases when a new route is wanted at once
    give_up: int = 0                     # increases when the frontier the robot walks to cannot be reached
    command: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    observation_age: float = 0.0
    note: str = ""
    safety: str = "init"
    reasons: list = field(default_factory=list)
    local_path: np.ndarray | None = None  # odometry frame
    adapter: dict | None = None          # what the robot adapter does with the commands, None = there is no adapter
    near: dict | None = None             # `NearField.status`, None = there has never been a depth picture
    model: dict | None = None            # what became of the newest path of the learned planner, None = there is none
    model_path: np.ndarray | None = None  # the rest of that path if it can be used, odometry frame

    def buffer(self) -> np.ndarray:
        meta = {k: getattr(self, k) for k in ("t", "goal_id", "mode", "replan", "give_up", "observation_age", "note", "safety", "adapter", "near", "model")}
        meta.update(command=[float(v) for v in self.command], reasons=list(self.reasons))
        return pack(meta, {k: np.asarray(v, np.float32) for k in ("local_path", "model_path") if (v := getattr(self, k)) is not None})

    @classmethod
    def read(cls, buf: np.ndarray) -> "Report":
        m, a = unpack(buf)
        return cls(**m, local_path=a.get("local_path"), model_path=a.get("model_path"))


class PoseHistory:
    """Estimated states of the last seconds with the interface of `Lio.state_at`, for a process without the odometry."""

    def __init__(self, seconds: float = 5.0, max_gap: float = 0.03):
        self.seconds, self.max_gap = seconds, max_gap
        self._parts: list[np.ndarray] = []
        self._rows = np.zeros((0, 14))

    def add(self, rows: np.ndarray) -> None:
        if not len(rows):
            return
        if self._parts and rows[0, 0] <= self._parts[-1][-1, 0]:
            self._parts.clear()          # another odometry session
        self._parts.append(np.array(rows))
        while self._parts[-1][-1, 0] - self._parts[0][-1, 0] > self.seconds:
            self._parts.pop(0)
        self._rows = np.concatenate(self._parts)

    def clear(self) -> None:
        self._parts, self._rows = [], np.zeros((0, 14))

    def state_at(self, t: float):
        """(T_world_imu, world velocity, body rate, 0.0), or None outside the history and inside a gap of it."""
        r = self._rows
        if not len(r) or not r[0, 0] <= t <= r[-1, 0]:
            return None
        k = max(1, int(np.searchsorted(r[:, 0], t)))
        if len(r) < 2:
            return None
        a, b = r[k - 1], r[k]
        if b[0] - a[0] > self.max_gap:
            return None                  # scans were skipped, a straight line would be a guess
        u = (t - a[0]) / max(b[0] - a[0], 1e-9)
        q = a[1:5] * (1 - u) + b[1:5] * (u if a[1:5] @ b[1:5] >= 0 else -u)   # neighbours are a few milliseconds apart
        m = a + u * (b - a)
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = quat_to_matrix(q), m[5:8]
        return T, m[8:11], m[11:14], 0.0
