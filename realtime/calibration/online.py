"""Recursive estimate of extrinsics, time offset and rolling-shutter readout from normal equations.

Two sources deliver (H, b) for d = [dtheta drho dt readout]:
  * PairCalibrator (pairs.py), for the camera's own images. This is the normal case.
  * ColorMap.calibration_sums(), but only against a map that was coloured with a calibration that is known
    to be good: a stored map of the site, or a map painted by another, calibrated camera. On a map that is
    painted by the camera under test these sums hardly react to a constant error.

The covariance does not come from H. Residuals of one image share pose, timing and exposure errors, so H
alone claims a precision that is orders of magnitude too good. The scatter of the gradients b between
groups (one group per keyframe) gives cov = H^-1 (sum b b') H^-1 instead.
"""
from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from realtime.calibration.pairs import PairCalibrator, PairSums
from realtime.calibration.state import LABELS, CameraCalibration


class Health(Enum):
    COLLECTING = "collecting"        # not enough data yet
    TRACKING = "tracking"            # still moving, or less precise than the targets
    CONVERGED = "converged"
    SUSPECT = "suspect"              # far from the nominal value, or new data contradict the estimate


@dataclass
class OnlineConfig:
    # Standard deviation of the nominal calibration: mounting tolerance and time stamp uncertainty.
    prior_sigma: tuple = (0.035, 0.035, 0.035, 0.04, 0.04, 0.04, 0.04, 0.0)  # rad, m, s, s; 0 = not estimated
    # Systematic floor (lens model, LiDAR range, odometry); more data of the same place do not reduce it. The
    # values follow the scatter between six separate 20 s windows, see docs/realtime/calibration.md.
    floor_sigma: tuple = (0.0017, 0.0017, 0.0017, 0.008, 0.008, 0.008, 0.002, 0.004)
    memory: float = 60.0             # effective number of groups kept, older information fades
    min_groups: int = 8              # before the first update
    max_ratio: float = 0.3           # a direction is updated when its std falls below this fraction of the prior
    max_step: float = 1.0            # largest step per update, in prior standard deviations
    min_count: int = 3               # samples or pairs per group
    gate: float = 3.0                # residual cost per sample relative to the running median
    target_sigma: tuple = (0.0035, 0.0035, 0.0035, 0.015, 0.015, 0.015, 0.005, 0.01)
    settled_step: float = 0.1        # steps below this fraction of the target count as settled
    settled_updates: int = 3
    change_size: float = 1.5         # the mounting has moved when new data ask for this many target sigmas ...
    change_sigma: float = 3.0        # ... that is this significant
    max_deviation: float = 3.0       # from the nominal value, in prior standard deviations
    # Direction of d that is taken as known, for example up for a robot on flat ground, where the height is not observable.
    fixed: tuple = (0.0,) * 8


@dataclass
class OnlineStatus:
    calibration: CameraCalibration   # unobservable directions keep the value they started with
    sigma: np.ndarray                # per component, unobservable directions keep the prior value
    observable: np.ndarray           # eigen-directions in use, rows, scaled by the prior sigma
    unobservable: np.ndarray
    health: Health
    reasons: list = field(default_factory=list)
    groups: int = 0
    rejected: int = 0

    def weak_components(self, config: OnlineConfig) -> list[str]:
        return [n for n, s, p in zip(LABELS, self.sigma, config.prior_sigma) if p > 0 and s > config.max_ratio * p]


@dataclass
class Solution:
    step: np.ndarray
    covariance: np.ndarray           # unobservable directions keep the prior variance
    observable: np.ndarray           # eigen-directions, rows, in units of the prior sigma
    unobservable: np.ndarray


def solve_observable(H: np.ndarray, b: np.ndarray, noise: np.ndarray, offset: np.ndarray, prior: np.ndarray, max_ratio: float,
                     dependence: float = 2.0, min_t: float = 3.0, fixed: np.ndarray | None = None) -> Solution:
    """Combines groups of normal equations H (n, 8, 8), b (n, 8) with the prior. `noise` has the shape of H.

    `offset` is the current state relative to the prior mean. `dependence` inflates the scatter of b because
    neighbouring groups share images. A direction is used when its standard deviation is below max_ratio of
    the prior and when its curvature exceeds min_t times the curvature that gradient noise can produce.
    `fixed`: unit vector, in units of the prior sigma, along which there is no step and no uncertainty.
    """
    free = prior > 0
    p = prior[free]
    n = np.zeros(len(p)) if fixed is None else fixed[free]
    Q = np.eye(len(p)) - np.outer(n, n)

    def scale(M: np.ndarray) -> np.ndarray:
        return M[:, free][:, :, free] * p[:, None] * p

    Hs, bs = Q @ scale(H) @ Q, b[:, free] * p @ Q
    val, vec = np.linalg.eigh(Hs.sum(0))
    g = bs @ vec
    t = val / (np.sqrt((np.einsum("ji,njk,ki->ni", vec, scale(noise), vec) ** 2).sum(0)) + 1e-12)
    # Scatter at the solution of the data alone; before the first step b is dominated by the common error.
    sig = (t > min_t) & (np.abs(n @ vec) < 0.5)
    rest = g + np.einsum("ji,njk,k->ni", vec, Hs, vec[:, sig] @ (-g.sum(0)[sig] / val[sig]))
    var = np.where(sig, dependence * (rest ** 2).sum(0) / np.maximum(val, 1e-12) ** 2, np.inf)
    ok = var < max_ratio ** 2
    V, z = vec[:, ok], offset[free] / p
    gain = 1.0 / (1.0 + var[ok])
    # Along each kept direction the data ask for -g/val and the prior for -z.
    y = -gain * g.sum(0)[ok] / val[ok] - (1.0 - gain) * (V.T @ z)
    d, cov = np.zeros(8), np.zeros((8, 8))
    d[free] = p * (V @ y)
    cov[np.ix_(free, free)] = Q @ (V @ np.diag(var[ok] * gain) @ V.T + vec[:, ~ok] @ vec[:, ~ok].T) @ Q * p[:, None] * p

    def full(v: np.ndarray) -> np.ndarray:
        out = np.zeros((v.shape[1], 8))
        out[:, free] = v.T
        return out

    return Solution(d, cov, full(V), full(vec[:, ~ok]))


def hold_unobservable(x: CameraCalibration, held: CameraCalibration, unobservable: np.ndarray, prior: np.ndarray) -> CameraCalibration:
    """Puts the unobservable directions of `x` back to the value they had in `held`. A direction can be observable at a
    coarse pyramid level or for a moment, move by centimetres, and then lose its support; what it has drifted to is
    not an estimate."""
    d = x.minus(held)
    z = np.divide(d, prior, out=np.zeros(8), where=prior > 0)
    return held.plus(d - prior * (unobservable.T @ (unobservable @ z)))


class OnlineCalibrator:
    """Fading-memory estimator over groups of normal equations. Feed it with `add`, then call `update`.

    The groups are kept (a few hundred numbers each) instead of only their sum, because the covariance and
    the tests need their scatter at the current estimate."""

    def __init__(self, nominal: CameraCalibration, config: OnlineConfig | None = None, start: CameraCalibration | None = None):
        self.cfg = config or OnlineConfig()
        self.nominal, self.x = nominal, start or nominal
        self._held = self.x
        self.prior = np.asarray(self.cfg.prior_sigma, float)
        n = self.prior * np.asarray(self.cfg.fixed, float)
        self.fixed = n / max(float(np.linalg.norm(n)), 1e-12)
        self.H, self.N, self.b, self.w = np.zeros((0, 8, 8)), np.zeros((0, 8, 8)), np.zeros((0, 8)), np.zeros(0)
        self.rejected, self.changed = 0, False
        self._costs: deque[float] = deque(maxlen=50)
        self._settled = 0
        self._solution = Solution(np.zeros(8), np.diag(self.prior ** 2), np.zeros((0, 8)), np.eye(8)[self.prior > 0])

    @property
    def groups(self) -> int:
        return len(self.w)

    @property
    def settled(self) -> bool:
        return self.groups >= self.cfg.min_groups and self._settled >= self.cfg.settled_updates

    def add(self, H: np.ndarray, b: np.ndarray, cost: float, count: float, at: CameraCalibration | None = None,
            noise: np.ndarray | None = None) -> bool:
        """One group: everything that shares an image. `at` is the calibration the sums were evaluated at."""
        if count < self.cfg.min_count or not (np.isfinite(H).all() and np.isfinite(b).all() and np.isfinite(cost)):
            self.rejected += 1
            return False
        c = cost / count
        if len(self._costs) >= 10 and c > self.cfg.gate * np.median(self._costs):
            self.rejected += 1  # light switched, occluded lens, lost odometry
            return False
        self._costs.append(c)
        if at is not None:
            b = b + H @ self.x.minus(at)
        w = self.w * (1.0 - 1.0 / self.cfg.memory)
        k = w > 0.05
        self.H, self.b, self.w = np.r_[self.H[k], H[None]], np.r_[self.b[k], b[None]], np.r_[w[k], 1.0]
        self.N = np.r_[self.N[k], (np.zeros((8, 8)) if noise is None else noise)[None]]
        return True

    def update(self) -> OnlineStatus:
        c, on = self.cfg, self.prior > 0
        if self.groups >= c.min_groups:
            offset = self.x.minus(self.nominal)
            w = self.w[:, None, None]
            self._solution = solve_observable(self.H * w, self.b * w[:, 0], self.N * w, offset, self.prior, c.max_ratio, fixed=self.fixed)
            d = self._solution.step
            size = float(np.linalg.norm(d[on] / self.prior[on]))
            d = d * min(1.0, c.max_step / max(size, 1e-12))
            self.x = self.x.plus(d)
            self.b = self.b + self.H @ d
            small = np.all(np.abs(d[on]) < c.settled_step * np.asarray(c.target_sigma)[on])
            self._settled = self._settled + 1 if small else 0
        return self.status()

    def contradiction(self, H: np.ndarray, b: np.ndarray, noise: np.ndarray) -> np.ndarray | None:
        """The step that these groups alone ask for, if it is large and significant."""
        s = solve_observable(H, b, noise, np.zeros(8), self.prior, self.cfg.max_ratio, fixed=self.fixed)
        sigma = np.sqrt(np.diag(s.covariance) + np.asarray(self.cfg.floor_sigma) ** 2)
        size = self.cfg.change_size * np.asarray(self.cfg.target_sigma)
        return s.step if ((np.abs(s.step) > size) & (np.abs(s.step) > self.cfg.change_sigma * sigma)).any() else None

    def sigma(self) -> np.ndarray:
        return np.sqrt(np.diag(self._solution.covariance) + np.where(self.prior > 0, np.asarray(self.cfg.floor_sigma) ** 2, 0.0))

    def status(self) -> OnlineStatus:
        c, reasons, on = self.cfg, [], self.prior > 0
        s = self.sigma()
        off = np.abs(self.x.minus(self.nominal))[on] / self.prior[on]
        wide = on & (s > np.asarray(c.target_sigma))
        if self.groups < c.min_groups:
            health = Health.COLLECTING
        else:
            health = Health.CONVERGED if self._settled >= c.settled_updates and not wide.any() else Health.TRACKING
            reasons += [f"{n} is not precise enough" for n, w in zip(LABELS, wide) if w]
        if (off > c.max_deviation).any():
            health = Health.SUSPECT
            reasons += [f"{n} is {v:.1f} prior sigma from nominal" for n, v in zip(np.array(LABELS)[on], off) if v > c.max_deviation]
        if self.changed:
            health = Health.SUSPECT
            reasons.append("recent images contradict the converged estimate")
        x = hold_unobservable(self.x, self._held, self._solution.unobservable, self.prior)
        return OnlineStatus(x, s, self._solution.observable, self._solution.unobservable, health, reasons, self.groups, self.rejected)

    def decay(self, keep: float) -> None:
        """Lets new data dominate; keep = 0 forgets everything but the estimate."""
        k = self.w * keep > 0.05
        self.H, self.b, self.N, self.w = self.H[k], self.b[k], self.N[k], self.w[k] * keep
        self._costs.clear()
        self._settled, self.changed = 0, False


@dataclass
class TrackerConfig:
    period: float = 0.5              # at most one keyframe per period [s]
    window: float = 25.0             # keyframes older than this are dropped; odometry must remember as long [s]
    levels: tuple = (3, 2, 1)        # coarse to fine; the next level starts when the current one has settled
    level_updates: int = 6           # ... and after at least this many updates
    monitor_groups: int = 12         # keyframes in the test for a moved camera
    monitor_gain: float = 0.97       # the proposed calibration must lower the median residual to this fraction
    stale_after: float = 10.0        # "converged" is withdrawn after this long without a usable keyframe pair [s]
    # Median of PairSums.mismatch over monitor_groups keyframes. GrandTour, two cameras: 0.50-0.72 with the dataset
    # calibration, 0.86 or more with 4 degrees of error.
    max_mismatch: float = 0.85


class CameraTracker:
    """Streaming calibration of one camera: keyframes in, status out. Runs in a background thread; one call
    costs a few pair evaluations and must not run in the odometry loop."""

    def __init__(self, pairs: PairCalibrator, nominal: CameraCalibration, config: OnlineConfig | None = None,
                 tracker: TrackerConfig | None = None, start: CameraCalibration | None = None):
        self.pairs, self.cfg = pairs, tracker or TrackerConfig()
        self.filter = OnlineCalibrator(nominal, config, start)
        self.stage = 0
        self.changes: list[float] = []   # times at which the mounting seems to have moved
        self._last = -np.inf
        self._at_level = 0
        self.settled = False             # the finest level has settled once; before that the error can be several sigma
        self.suspicions = 0              # 1 = one set of keyframes contradicts the estimate, the next one decides
        self._monitor: deque[tuple] = deque(maxlen=self.cfg.monitor_groups)
        self.informed = -np.inf          # stamp of the last keyframe that was used
        self._refused = 0                # keyframes refused in a row because of their residual
        self._mismatch: deque[float] = deque(maxlen=self.cfg.monitor_groups)

    @property
    def lost(self) -> bool:
        """The images do not match at all with the estimate, or no longer resemble what was seen before.

        A large knock or a step of the camera clock ends here. It is outside the region in which the normal equations mean
        anything, so the step test in _moved cannot see it and the estimate stays where it was, with a small sigma."""
        full = len(self._mismatch) == self.cfg.monitor_groups
        return self._refused >= self.cfg.monitor_groups or (full and float(np.median(self._mismatch)) > self.cfg.max_mismatch)

    def _report(self, status: OnlineStatus, t: float) -> OnlineStatus:
        """Withdraws "converged" when the newest images do not support it."""
        if self.suspicions:
            status.health = Health.SUSPECT
            status.reasons.append("the last images contradict the estimate, waiting for confirmation")
        if self.lost:
            status.health = Health.SUSPECT
            status.reasons.append("the images do not match with this calibration: the camera has moved a lot, its clock has jumped, the "
                                  "images are degraded, or the robot's own arms are in view; start again from a coarse calibration")
        elif status.health is Health.CONVERGED and t - self.informed > self.cfg.stale_after:
            status.health = Health.TRACKING
            status.reasons.append(f"no usable keyframe pair for {t - self.informed:.0f} s")
        return status

    def _moved(self, i: int, x: CameraCalibration) -> CameraCalibration | None:
        """Tests the newest keyframes and returns a new starting point when the camera has moved.

        The test runs one level coarser than the estimate: after a knock of a degree the finest level is outside
        its convergence region and only creeps towards the new value. The coarse level can be biased by several
        tenths of a degree, so its proposal counts only if it also lowers the residual at the finest level. Two
        separate sets of keyframes have to agree; this rejects short disturbances but not
        all false alarms (1 of 8 undisturbed 90 s runs), so a change is a request for a check, not a proof."""
        s = self.pairs.sums(x, self.cfg.levels[max(0, len(self.cfg.levels) - 2)], lambda a, b: a == i or b == i)
        if s:
            self._monitor.append((sum(q.H for q in s), sum(q.b_vec for q in s), joint_noise(s), x))
        if len(self._monitor) < self.cfg.monitor_groups:
            return None
        H, b, noise, at = zip(*self._monitor)
        step = self.filter.contradiction(np.array(H), np.array([g + h @ x.minus(y) for h, g, y in zip(H, b, at)]), np.array(noise))
        if step is None:
            self.suspicions = 0
            return None
        self._monitor.clear()
        first, new = i - self.cfg.monitor_groups, x.plus(step)
        before, after = ({(q.a, q.b): q.rms for q in self.pairs.sums(c, self.level, lambda a, b: max(a, b) > first)} for c in (x, new))
        ratio = [after[k] / before[k] for k in before.keys() & after.keys()]
        self.suspicions = self.suspicions + 1 if ratio and np.median(ratio) < self.cfg.monitor_gain else 0
        return new if self.suspicions >= 2 else None

    @property
    def level(self) -> int:
        return self.cfg.levels[self.stage]

    def wants(self, t: float) -> bool:
        return t - self._last >= self.cfg.period

    def offer(self, image: np.ndarray, t: float, cloud: np.ndarray) -> OnlineStatus:
        """`cloud`: world points of the scans around t, including some after t."""
        self._last = t
        self.pairs.drop_before(t - self.cfg.window)
        x, i = self.filter.x, self.pairs.add(image, t, cloud)
        self.pairs.link(x, self.level)
        s = self.pairs.sums(x, self.level, lambda a, b: a == i or b == i)
        if not s:
            return self._report(self.filter.status(), t)
        used = self.filter.add(sum(q.H for q in s), sum(q.b_vec for q in s), sum(q.rms for q in s), len(s), x, joint_noise(s))
        self._refused = 0 if used else self._refused + 1
        self.informed = t if used else self.informed
        self._mismatch.append(float(np.median([q.mismatch for q in s])))
        before = self.filter.x
        status = self.filter.update()
        if self.filter.groups < self.filter.cfg.min_groups:
            return self._report(status, t)
        self._at_level += 1
        moved = np.abs(self.filter.x.minus(before)) > 0.5 * np.asarray(self.filter.cfg.target_sigma)
        finest = self.stage == len(self.cfg.levels) - 1
        self.settled = finest and (self.settled or self.filter.settled)
        moved_to = self._moved(i, x) if self.settled else None
        if moved_to is not None:
            self.filter.x, self.filter.changed, self.suspicions = moved_to, True, 0
            status = self.filter.status()
            self.changes.append(t)
            self.stage, self._at_level, self.settled = max(0, len(self.cfg.levels) - 2), 0, False
            self.pairs.drop_before(np.inf)  # images from before and after the knock must not be paired
            self._mismatch.clear()
            self.filter.decay(0.0)
        elif not finest and self._at_level >= self.cfg.level_updates and not moved.any():
            self.stage, self._at_level = self.stage + 1, 0
            self.filter.decay(0.3)
        return self._report(status, t)


def joint_noise(sums: Sequence[PairSums]) -> np.ndarray:
    """Noise of a sum of independent pairs. Adding the matrices would treat them as fully dependent."""
    return sum(q.noise for q in sums) / np.sqrt(len(sums))


def group_by_keyframe(sums: Iterable[PairSums]) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(H, b, noise) per keyframe; every pair is split evenly between its two keyframes."""
    groups: dict[int, list[PairSums]] = {}
    for s in sums:
        groups.setdefault(s.a, []).append(s)
        groups.setdefault(s.b, []).append(s)
    g = list(groups.values())
    return (np.array([0.5 * sum(q.H for q in s) for s in g]), np.array([0.5 * sum(q.b_vec for q in s) for s in g]),
            np.array([np.sqrt(0.5) * joint_noise(s) for s in g]))


@dataclass
class RefineResult:
    calibration: CameraCalibration
    sigma: np.ndarray
    covariance: np.ndarray
    observable: np.ndarray
    unobservable: np.ndarray
    residual: float          # median noise level of the pairs, log intensity
    iterations: int
    last_step: np.ndarray
    pairs: int
    history: list


def refine(pairs: PairCalibrator, start: CameraCalibration, nominal: CameraCalibration | None = None, config: OnlineConfig | None = None,
           levels: Sequence[int] = (3, 2, 1), iterations: int = 6, tolerance: float = 0.05) -> RefineResult:
    """Batch solution over all keyframes in `pairs`, coarse to fine. Used for the first calibration and for
    checks; it re-linearises everything and therefore tolerates larger initial errors than the recursion."""
    c = config or OnlineConfig()
    prior, floor = np.asarray(c.prior_sigma, float), np.asarray(c.floor_sigma, float)
    nominal, x, n, hist = nominal or start, start, 0, []
    pairs.link(start)
    for level in levels:
        pairs.prepare(x, level)
        for _ in range(iterations):
            s = pairs.sums(x, level)
            if len(s) < 3:
                raise RuntimeError("not enough keyframe pairs with a common view")
            r = solve_observable(*group_by_keyframe(s), x.minus(nominal), prior, c.max_ratio, dependence=4.0)
            d = r.step
            size = float(np.linalg.norm(d[prior > 0] / prior[prior > 0]))
            d = d * min(1.0, c.max_step / max(size, 1e-12))
            x, n = x.plus(d), n + 1
            hist.append((level, x))
            if np.all(np.abs(d) <= tolerance * np.asarray(c.target_sigma)):
                break
    x = hold_unobservable(x, start, r.unobservable, prior)
    cov = r.covariance + np.diag(np.where(prior > 0, floor ** 2, 0.0))
    return RefineResult(x, np.sqrt(np.diag(cov)), cov, r.observable, r.unobservable,
                        float(np.median([q.rms for q in s])), n, d, len(s), hist)
