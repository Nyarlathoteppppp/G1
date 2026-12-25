"""Hooks into PairCalibrator: what the first evaluation after every keyframe looks like. Import it before the tracker runs. Scratch only."""
import numpy as np
from realtime.calibration.pairs import PairCalibrator
LOG = []                      # (stamp, level, pairs, median rms, median spread of unrelated patches, median mismatch, points per pair)
_add, _sums = PairCalibrator.add, PairCalibrator.sums
def add(self, image, t, cloud):
    self._fresh = t
    return _add(self, image, t, cloud)
def sums(self, calib, level, only=None):
    out = _sums(self, calib, level, only)
    if getattr(self, "_fresh", None) is not None:
        t, self._fresh = self._fresh, None
        if out:
            q = np.array([[s.rms, s.rms / max(s.mismatch, 1e-3), s.mismatch, s.count] for s in out])
            LOG.append((t, level, len(out), *np.median(q, 0)))
        else:
            LOG.append((t, level, 0, np.nan, np.nan, np.nan, 0))
    return out
PairCalibrator.add, PairCalibrator.sums = add, sums
