"""Top-down pictures of the navigation state, for debugging and documentation."""
from __future__ import annotations

import cv2
import numpy as np

from realtime.geometry import inv, transform, yaw_of

COLORS = np.array([[70, 66, 62], [235, 235, 232], [40, 40, 40], [60, 60, 200]], np.uint8)  # BGR: unknown, free, obstacle, drop


def draw_grid(state: np.ndarray, scale: int = 5, esdf: np.ndarray | None = None) -> np.ndarray:
    img = COLORS[np.minimum(state, 3)]
    if esdf is not None:
        near = (state == 1) & (esdf < 0.6)
        shade = np.clip(1 - 0.35 * (1 - esdf / 0.6), 0, 1)[..., None]
        img = np.where(near[..., None], (img * shade * [0.85, 0.95, 1.0]).astype(np.uint8), img)
    return cv2.resize(img[::-1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)


class PlanView:
    def __init__(self, state, origin, cell, scale=5, esdf=None):
        self.img = draw_grid(state, scale, esdf)
        self.origin, self.cell, self.scale, self.h = np.asarray(origin, float), cell, scale, state.shape[0]

    def px(self, p) -> np.ndarray:
        q = (np.atleast_2d(p)[:, :2] - self.origin) / self.cell * self.scale
        return np.column_stack([q[:, 0], self.h * self.scale - q[:, 1]]).astype(np.int32)

    def line(self, p, color, width=2):
        if p is not None and len(p) > 1:
            cv2.polylines(self.img, [self.px(p)], False, color, width, cv2.LINE_AA)
        return self

    def disc(self, p, r, color, fill=-1):
        cv2.circle(self.img, tuple(int(v) for v in self.px(p)[0]), max(2, int(r / self.cell * self.scale)), color, fill, cv2.LINE_AA)
        return self

    def arrow(self, p, yaw, length, color):
        a = self.px(p)[0]
        b = self.px(np.asarray(p, float)[:2] + length * np.array([np.cos(yaw), np.sin(yaw)]))[0]
        cv2.arrowedLine(self.img, tuple(int(v) for v in a), tuple(int(v) for v in b), color, 2, cv2.LINE_AA, tipLength=0.3)
        return self

    def text(self, s, line=0):
        cv2.putText(self.img, s, (8, 20 + 20 * line), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (20, 120, 20), 1, cv2.LINE_AA)
        return self


def local_view(core, nav, scale: int = 5) -> np.ndarray:
    """Local map of a RealtimeCore with the current plan."""
    lm = core.local
    v = PlanView(lm.state, lm.grid_origin, lm.config.cell, scale, lm.esdf)
    T_om = inv(core.backend.T_map_odom)
    if nav is not None and nav.global_path is not None:
        v.line(transform(T_om, np.column_stack([nav.global_path, np.zeros(len(nav.global_path))])), (200, 140, 0))
    if nav is not None and nav.local_path is not None:
        v.line(nav.local_path, (0, 140, 0), 2)
    for t in lm.tracks:
        v.disc(t.position, t.radius, (0, 0, 220), 2).arrow(t.position, np.arctan2(t.velocity[1], t.velocity[0]), float(np.linalg.norm(t.velocity)), (0, 0, 220))
    p = core.body_pose(core.last_scan.t)
    if p is not None:
        v.disc(p[0][:2, 3], 0.25, (200, 80, 0), 2).arrow(p[0][:2, 3], yaw_of(p[0]), 0.5, (200, 80, 0))
    if nav is not None:
        v.text(f"{nav.mode.value} cmd {np.round(nav.command, 2)} limit {nav.speed_limit:.2f} ttc {nav.time_to_collision:.1f} {nav.note}")
    return v.img
