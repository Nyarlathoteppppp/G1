"""Goes to a thing that is only known by name, through rooms the robot has never seen.

`Semantics` sends views to a detector that runs in another process and needs between 0.1 s and several seconds. The
answers are written into the object map at the place where the picture was taken, however late they come.
`ObjectSearch` is the task: ask the object map, explore while it knows nothing, walk to the best candidate, look at it
from close by, accept it or rule it out and go on. A detector is often wrong from afar, so nothing is reported as found
before it has been confirmed from the standing place next to it. Exploring has two parts, ground that the LiDAR has not
seen and surfaces that the camera has not looked at; what promises more surface per second comes first.

Both belong to the mapping process. The control process only sees ordinary goals and keeps its own safety rules.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from realtime import _core
from realtime.geometry import inv, rotation_angle, transform, yaw_of
from realtime.semantic_memory.coverage import CoverageConfig, ViewPlace, in_picture, next_view, surfaces
from realtime.semantic_memory.depth import PatchDepth, PatchDepthConfig, PointWindow, View, ViewConfig, patch_depth, render_view
from realtime.semantic_memory.objects import Match, places_in_map
from realtime.semantic_memory.resolve import Resolution, ResolveConfig, ResolveStatus, Target, resolve
from realtime.sensors.types import CameraModel
from realtime.vision.open_vocabulary import Detections, text_score


@dataclass
class SemanticsConfig:
    before: float = 2.0              # LiDAR points used from before an exposure [s]
    after: float = 0.4               # and from after it [s]
    distance: float = 0.4            # without a task a picture is only taken after so much travel [m]
    angle: float = 0.30              # or rotation [rad]
    max_yaw_rate: float = 1.2        # faster turns blur the picture [rad/s]
    view: ViewConfig = field(default_factory=lambda: ViewConfig(patch=16))
    depth: PatchDepthConfig = field(default_factory=PatchDepthConfig)
    coverage: CoverageConfig = field(default_factory=CoverageConfig)


@dataclass
class _Waiting:
    view: View
    keyframe: int
    depth: PatchDepth | None = None


@dataclass
class Seen:
    """What one picture showed, for the check from close by. Positions in the map frame of that moment."""
    t: float
    positions: np.ndarray            # (N, 3), NaN where the LiDAR gave no distance
    found: Detections


class Semantics:
    """`detector` has `busy`, `submit(image, t, phrases) -> bool` and `poll() -> (t, Detections, {phrase: vector}) | None`."""

    def __init__(self, server, detector, config: SemanticsConfig | None = None):
        self.map, self.detector, self.cfg = server, detector, config or SemanticsConfig()
        self.texts: dict[str, np.ndarray] = {}
        self.phrases: list[str] = []         # sent along with every picture
        self.eager = False                   # a task is running: take pictures as fast as the detector answers
        self.seen: deque[Seen] = deque(maxlen=50)
        self.pictures = self.answers = self.lost = 0
        self.floor_angle = 0.8               # how far below the horizon the camera sees [rad]
        self._window = PointWindow(self.cfg.before + self.cfg.after + 0.3)
        self._waiting: dict[float, _Waiting] = {}
        self._answer: tuple | None = None
        self._last: np.ndarray | None = None

    def clear(self) -> None:
        """The odometry has started anew."""
        self._window = PointWindow(self._window.seconds)
        self._waiting.clear(), self.seen.clear()
        self._answer = self._last = None

    def move(self, T: np.ndarray, newest: int) -> None:
        """The map has moved into another frame, and `newest` is the last keyframe before keyframes of another map."""
        for s in self.seen:
            s.positions = transform(T, s.positions)
        for w in self._waiting.values():
            w.keyframe = min(w.keyframe, newest)

    def on_scan(self, p) -> None:
        points = np.delete(p.points, p.moving, 0) if len(p.moving) else p.points
        self._window.add(p.t, transform(p.T_odom_imu, points).astype(np.float32))
        for t, w in self._waiting.items():
            if w.depth is None and p.t >= t + self.cfg.after:
                w.depth = patch_depth(self._window.around(t, self.cfg.before, self.cfg.after), w.view, self.cfg.depth)

    def on_image(self, cam: CameraModel, image: np.ndarray, t: float, T_odom_cam: np.ndarray, rate: np.ndarray) -> bool:
        """`t`: middle of the exposure on the clock of the scans. Returns whether the picture went to the detector."""
        if self.detector.busy or np.linalg.norm(rate) > self.cfg.max_yaw_rate:
            return False
        if self._last is not None and not self.eager:
            d = inv(self._last) @ T_odom_cam
            if np.linalg.norm(d[:3, 3]) < self.cfg.distance and rotation_angle(d[:3, :3]) < self.cfg.angle:
                return False
        view = render_view(image, cam, T_odom_cam, self.cfg.view, t)
        if not self.detector.submit(view.image, t, list(self.phrases)):
            return False
        self._last = T_odom_cam
        rows = np.flatnonzero(view.patch_valid.any(1))
        if len(rows):                        # the lowest picture row that the real camera covers
            v = (rows[-1] + 1) * view.patch
            down = -T_odom_cam[2, 2]         # sine of the angle of the optical axis below the horizon
            self.floor_angle = float(np.arcsin(np.clip(down, -1, 1)) + np.arctan((v - view.K[1, 2]) / view.K[1, 1]))
        view.image = view.image[:, :, :1]    # only its size is needed from here on
        self._waiting[t] = _Waiting(view, self.map.backend.current_id)
        self.pictures += 1
        return True

    def step(self, now: float) -> bool:
        """Takes over a finished answer. Returns whether the object map has changed."""
        if self._answer is None:
            self._answer = self.detector.poll()
            if self._answer is None:
                return False
        t, found, texts = self._answer
        self.texts.update(texts)
        w = self._waiting.get(t)
        if w is not None and w.depth is None and self.map.packet is not None and self.map.packet.t < t + self.cfg.after + 1.0:
            return False                     # the scans after the exposure are still on their way
        self._answer = None
        self._waiting = {k: v for k, v in self._waiting.items() if k > t}
        if w is None or w.depth is None:
            self.lost += 1
            return False
        b = self.map.backend
        T, things = b.T_map_odom, self.map.things
        if w.keyframe < len(b.keyframes):    # a loop closure may have moved the place since then
            k = b.keyframes[w.keyframe]
            T = k.T_map_imu @ inv(k.T_odom_imu)
        places = places_in_map(found, w.depth, self.cfg.view.patch, T, things.cfg)
        things.note_missing(things.add(t, found, places, w.keyframe), w.depth, w.view.patch, w.view.K, T @ w.view.T_ref_view)
        p = self.map.packet
        xy = surfaces(p.local.state, p.local.grid_origin, p.local.config.cell)       # around the robot, still in the odometry frame
        xy, ground = transform(b.T_map_odom, np.column_stack([xy, np.zeros(len(xy))]))[:, :2], self.map.ground()
        things.looked.add(xy[in_picture(w.view, T @ w.view.T_ref_view, xy, ground, self.map.color, self.cfg.coverage)], w.keyframe, t)
        self.seen.append(Seen(t, np.array([np.full(3, np.nan) if p is None else p.center for p in places]).reshape(-1, 3), found))
        self.answers += 1
        return True


class SearchState(str, Enum):
    ASKING = "asking"                # waits for the first answer of the detector, which carries the vector of the phrase
    EXPLORING = "exploring"
    SCANNING = "scanning"            # turns the camera to surfaces that have not been in a picture
    LOOKING = "looking"              # on the way to a place from which a candidate can be seen better
    APPROACHING = "approaching"
    CHECKING = "checking"
    FOUND = "found"
    UNCONFIRMED = "unconfirmed"      # the detector is silent; the robot may stand next to a candidate
    NOT_FOUND = "not_found"
    CANCELLED = "cancelled"


@dataclass
class SearchConfig:
    accept: float = 0.25             # a thing with this score is worth the way to it
    doubtful: float = 0.12           # and with this one when nothing is left to explore
    min_views: int = 2               # seen so often before the robot changes its way for it
    confirm: float = 0.25            # score needed from close by ...
    confirm_views: int = 2           # ... in so many pictures
    refuse_views: int = 4            # so many pictures without it rule the candidate out
    check_time: float = 25.0         # longest wait for the pictures of a check [s]
    silent_time: float = 90.0        # and for a detector that does not answer at all; it needs a minute to start again [s]
    ruled_out_radius: float = 0.6    # a wrong thing may come back with another number at the same place [m]
    attempts: int = 2                # so often the robot tries to get to a thing, the second time when nothing is left to explore
    moved: float = 0.4               # the way is planned again when the position has improved by more [m]
    ask_time: float = 6.0            # exploration starts after this time even without the vector of the phrase [s]
    period: float = 0.5              # [s]
    eye_height: float = 1.2          # camera above the ground [m]
    resolve: ResolveConfig = field(default_factory=ResolveConfig)


class ObjectSearch:
    def __init__(self, semantics: Semantics, phrase: str, now: float, config: SearchConfig | None = None):
        self.sem, self.map, self.phrase, self.cfg = semantics, semantics.map, phrase, config or SearchConfig()
        self.state, self.started, self.ended = SearchState.ASKING, now, None
        self.target: Match | None = None
        self.ruled_out: list[tuple[int, np.ndarray, str]] = []
        self.postponed: list[tuple[int, np.ndarray, str]] = []       # could not be reached yet
        self._attempts: dict[int, int] = {}
        self.log: list[tuple[float, str]] = []
        self.goal_id = 0
        self._since = now
        self._next = -np.inf
        self._place: np.ndarray | None = None        # where the robot went to have a better look
        self._view: ViewPlace | None = None          # of the state SCANNING
        self._arrived: float | None = None
        self._looked_since = -np.inf                 # pictures of earlier tasks count at first
        self.looked_at = 0.0                         # share of the known surfaces
        semantics.phrases, semantics.eager = [phrase], True
        self.map.planner.cancel()

    done = property(lambda self: self.ended is not None)

    def status(self) -> dict:
        t = self.target
        return {"phrase": self.phrase, "state": self.state.value, "candidate": None if t is None else [round(float(v), 2) for v in t.position],
                "score": None if t is None else round(t.score, 3), "ruled_out": len(self.ruled_out), "things": len(self.map.things)}

    # ---- once per background round ------------------------------------------------------------
    def step(self, now: float) -> None:
        if self.done:
            return
        plan, r = self.map.planner, self.map.report
        if self.state is SearchState.ASKING:
            if plan.goal is not None:
                self._end(now, SearchState.CANCELLED)
            elif self.phrase in self.sem.texts or now - self._since > self.cfg.ask_time:
                if not self._choose(now, self.cfg.accept):
                    self._explore(now)
            return
        if plan.goal is None or plan.goal.id != self.goal_id:      # another order was given
            return self._end(now, SearchState.CANCELLED)
        mine = r.goal_id == self.goal_id
        arrived, failed = mine and r.mode == "arrived", mine and r.mode == "failed"
        if self.state is SearchState.CHECKING:
            return self._check(now)
        if self.state in (SearchState.APPROACHING, SearchState.LOOKING):
            if arrived and self.state is SearchState.APPROACHING:
                self._to(now, SearchState.CHECKING)
            elif arrived:
                if not self._choose(now, self.cfg.doubtful):
                    self._explore(now)
            elif failed:
                self._postpone(now, "unreachable")
            elif now >= self._next:
                self._next = now + self.cfg.period
                self._follow(now)
            return
        if now < self._next:
            return
        self._next = now + self.cfg.period
        if self.state is SearchState.SCANNING:
            return self._scan(now, arrived, failed)
        if self._choose(now, self.cfg.accept) or self._look_around(now, failed) or not (failed or plan.exhausted):
            return
        if self._looked_since < self.started:        # the thing may have been put where an earlier task has looked
            self._looked_since = self.started
            self._note(now, "looking again at what was seen before this task")
            return
        self.postponed.clear()                       # what could not be reached before, and what earlier tasks have refused
        if not self._choose(now, self.cfg.doubtful, last_chance=True):
            self._end(now, SearchState.NOT_FOUND)

    def move(self, shift) -> None:
        """The map has been corrected, see `GlobalPlanner.follow`."""
        def at(p):
            return transform(shift(p), p[None])[0]
        self.ruled_out = [(i, at(p), why) for i, p, why in self.ruled_out]
        self.postponed = [(i, at(p), why) for i, p, why in self.postponed]
        if self.target is not None:
            self.target.position = at(self.target.position)
        if self._place is not None:
            self._place = at(np.array([*self._place[:2], 0.0]))[:2]
        if self._view is not None:
            v = self._view
            v.points = np.array([at(np.array([*p, 0.0]))[:2] for p in v.points])

    # ---- candidates ---------------------------------------------------------------------------
    def _candidates(self, minimum: float, last_chance: bool = False) -> list[Match]:
        text, things = self.sem.texts.get(self.phrase), self.map.things
        if text is None:
            return []
        not_now = self.ruled_out + self.postponed
        wrong = [i for i, _, _ in not_now] + ([] if last_chance else [i for i, q in things.refused if q == self.phrase])
        out = things.query(text, minimum, 1 if last_chance else self.cfg.min_views, 12, wrong, last_chance)
        return [m for m in out if all(np.linalg.norm(m.position - p) > self.cfg.ruled_out_radius for _, p, _ in not_now)][:6]

    def _choose(self, now: float, minimum: float, last_chance: bool = False) -> bool:
        """Sends the robot to the best candidate. Returns False when there is none to go to."""
        while True:
            c = self._candidates(minimum, last_chance)
            if not c:
                return False
            z = self._resolve(c)
            m = c[max(0, z.target_index)]
            if z.ok:
                return self._go(now, SearchState.APPROACHING, m, z)
            if z.status is ResolveStatus.UNKNOWN_AREA and z.position is not None:
                again = self._place is not None and self.target is not None and self.target.index == m.index and np.linalg.norm(self._place - z.position) < 0.5
                if not again:
                    self._place = np.array(z.position)
                    return self._go(now, SearchState.LOOKING, m, z)
            self._put_off(now, m, z.status.value)    # the map may still grow until there is a way

    def _snapshot(self, include=()):
        """Navigation map with the newest scan on top: (state, distance to obstacles, origin)."""
        s, p = self.map, self.map.packet
        return s.grid.snapshot(s.grid.make_patch(-1, p.local, p.T_odom_imu, compress=False), s.backend.T_map_odom, include)

    def _resolve(self, candidates: list[Match]) -> Resolution:
        s, c, ground, targets = self.map, self.cfg, self.map.ground(), []
        for m in candidates:
            r = 0.5 * min(m.size, 2.0)
            around = m.position + r * np.array([[1.0, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0]])
            # Low things are only in the picture from some distance.
            below = max(0.0, ground + c.eye_height - m.position[2])
            need = below / np.tan(np.clip(self.sem.floor_angle - 0.09, 0.2, 1.4)) - r
            targets.append(Target(around, 0.1, m.score, self.phrase, max(c.resolve.distance, min(need, 2.0))))
        state, esdf, origin = self._snapshot([t.center[:2] for t in targets])
        c.resolve.ground, c.resolve.eye_height = ground, c.eye_height
        return resolve(0, targets, s.T_map_body()[:2, 3], state, esdf, origin, s.grid.cell, c.resolve,
                       lambda eye, q: s.color.sees(eye, q, 0.45))

    def _follow(self, now: float) -> None:
        """Keeps the goal at the thing while its position improves on the way, and while the ground around it becomes known."""
        things, k = self.map.things, self.map.things.get(self.target.index)
        text = self.sem.texts.get(self.phrase)
        if k is None:
            self._note(now, "candidate was replaced")
            return self._explore(now) if not self._choose(now, self.cfg.accept) else None
        score = float(text_score(things.vector[k:k + 1] / max(1e-6, float(np.linalg.norm(things.vector[k]))), things.shift[k:k + 1], things.scale[k:k + 1], text)[0, 0])
        if score < 0.5 * self.cfg.doubtful:
            self._rule_out(now, "lost its score")
        elif np.linalg.norm(things.position[k] - self.target.position) > self.cfg.moved:
            self._place = None
            if not self._choose(now, min(self.cfg.accept, score)):
                self._explore(now)
        elif self.state is SearchState.LOOKING:
            z = self._resolve([self.target])
            if z.ok:
                self._go(now, SearchState.APPROACHING, self.target, z)

    def _check(self, now: float) -> None:
        """Counts the pictures from the standing place that show the thing where it should be."""
        c, m, text = self.cfg, self.target, self.sem.texts[self.phrase]
        reach, yes, total, best, anything = 0.5 + 0.5 * min(m.size, 2.0), 0, 0, 0.0, False
        for s in self.sem.seen:
            if s.t <= self._since + 0.2:     # the robot was still turning
                continue
            total += 1
            near = np.linalg.norm(s.positions - m.position, axis=1) < reach if len(s.positions) else np.zeros(0, bool)
            score = float(s.found.scores(text)[near, 0].max()) if near.any() else 0.0
            yes, best, anything = yes + (score >= c.confirm), max(best, score), anything or bool(near.any())
        if yes >= c.confirm_views:
            m.score = best
            k = self.map.things.get(m.index)
            if k is not None:
                m.position, m.views = self.map.things.position[k].copy(), int(self.map.things.views[k])
            self._end(now, SearchState.FOUND)
        elif total - yes >= c.refuse_views:
            if anything:                     # the next task need not come here for it
                self.map.things.refused.add((m.index, self.phrase))
            else:                            # nothing at all stands there any more
                self.map.things.remove([m.index])
            self._rule_out(now, f"not confirmed from close by, best score {best:.2f}" if anything else "it is gone")
        elif total and now - self._since > c.check_time:
            self._rule_out(now, f"only {yes} of {total} pictures confirm it")
        elif now - self._since > c.silent_time:
            self._end(now, SearchState.UNCONFIRMED)

    # ---- surfaces without a picture -----------------------------------------------------------
    def _look_around(self, now: float, no_frontier: bool = False) -> bool:
        """Goes to where the camera sees the most surface that has not been in a picture, unless walking on into the unknown
        promises more."""
        s, c = self.map, self.sem.cfg.coverage
        state, esdf, origin = self._snapshot()
        looked = s.things.looked.mask(state.shape, origin, self._looked_since)
        unseen, everything = surfaces(state, origin, s.grid.cell, looked), surfaces(state, origin, s.grid.cell)
        self.looked_at = 1 - len(unseen) / max(1, len(everything))
        T, grid = s.T_map_body(), _core.Grid(state, esdf, s.grid.cell, origin)
        travel = _core.cost_to_go(grid, T[None, :2, 3], np.zeros(1, np.float32))
        v = next_view(unseen, state, esdf, origin, s.grid.cell, travel, T[:2, 3], yaw_of(T), s.ground(), self.cfg.eye_height, s.color, c)
        frontiers = [] if no_frontier else s.planner.open_frontiers(grid, T[:2, 3])
        if v is None or v.rate < max((c.rate(f.cost) for f in frontiers), default=0.0):
            return False
        self.target, self._place, self._view, self._arrived = None, None, v, None
        self.goal_id = self.map.planner.go_to(v.position, v.yaw, self.phrase, again=True).id
        self._to(now, SearchState.SCANNING)
        self._note(now, f"looking at {v.gain:.1f} m of surface from ({v.position[0]:.2f}, {v.position[1]:.2f}), {v.rate:.2f} m/s, {self.looked_at:.0%} seen")
        return True

    def _scan(self, now: float, arrived: bool, failed: bool) -> None:
        if self._choose(now, self.cfg.accept):       # something has turned up
            return
        looked = self.map.things.looked
        if arrived and self._arrived is None:
            self._arrived = now
        done = self._arrived is not None and any(s.t > self._arrived + 0.2 for s in self.sem.seen)
        if done or failed:                           # what is still without a picture cannot be seen from there
            looked.add(self._view.points, self.map.backend.current_id, now)
        elif self._arrived is not None:
            if now - self._arrived > self.cfg.silent_time:
                self._end(now, SearchState.UNCONFIRMED)
            return
        else:                                        # the pictures on the way may have shown it all
            q = self._view.points
            lo = q.min(0) - 1.0
            m = looked.mask(tuple(np.ceil((q.max(0) + 1.0 - lo) / looked.cell).astype(int)[::-1]), lo, self._looked_since)
            i = np.floor((q - lo) / looked.cell).astype(int)
            if m[i[:, 1], i[:, 0]].mean() < 0.8:
                return
        if not self._look_around(now):
            self._explore(now)

    # ---- transitions --------------------------------------------------------------------------
    def _name(self, m: Match) -> str:
        return f"thing {m.index} at ({m.position[0]:.2f}, {m.position[1]:.2f}, {m.position[2]:.2f}), score {m.score:.2f}, {m.views} views"

    def _note(self, now: float, text: str) -> None:
        self.log.append((round(now - self.started, 2), text))

    def _to(self, now: float, state: SearchState) -> None:
        self.state, self._since, self._next = state, now, now + self.cfg.period

    def _go(self, now: float, state: SearchState, m: Match, z: Resolution) -> bool:
        self.target = m
        self.goal_id = self.map.planner.go_to(z.position, z.yaw, self.phrase, again=True).id
        self._to(now, state)
        self._note(now, f"{state.value} {self._name(m)}")
        return True

    def _explore(self, now: float) -> None:
        self.target = self._place = self._view = None
        self.goal_id = self.map.planner.explore(self.phrase, again=True).id
        self._to(now, SearchState.EXPLORING)
        self._note(now, "exploring")

    def _rule_out(self, now: float, why: str) -> None:
        m, self._place = self.target, None
        self.ruled_out.append((m.index, m.position.copy(), why))
        self._note(now, f"ruled out {self._name(m)}: {why}")
        if not self._choose(now, self.cfg.accept):
            self._explore(now)

    def _put_off(self, now: float, m: Match, why: str) -> None:
        self._attempts[m.index] = n = self._attempts.get(m.index, 0) + 1
        (self.postponed if n < self.cfg.attempts else self.ruled_out).append((m.index, m.position.copy(), why))
        self._note(now, f"{'postponed' if n < self.cfg.attempts else 'ruled out'} {self._name(m)}: {why}")

    def _postpone(self, now: float, why: str) -> None:
        self._put_off(now, self.target, why)
        self._place = None
        if not self._choose(now, self.cfg.accept):
            self._explore(now)

    def cancel(self, now: float) -> None:
        self._end(now, SearchState.CANCELLED)

    def _end(self, now: float, state: SearchState) -> None:
        self.state, self.ended = state, now
        self.sem.phrases, self.sem.eager = [], False
        self._note(now, state.value if self.target is None or state is not SearchState.FOUND else f"found {self._name(self.target)}")
