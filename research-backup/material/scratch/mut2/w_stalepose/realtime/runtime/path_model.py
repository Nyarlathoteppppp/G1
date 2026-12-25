"""Asks a learned planner which way it would take for the next few metres.

The mapping half has what such a model wants to know: the picture, where the camera was when it was taken, and the route. The
answer goes to the control half together with that pose. There it is held against what the LiDAR shows now, see
`navigation/reanchor.py`, and it has a say in the choice of the next command only if the operator wants that.
"""
from __future__ import annotations

from collections import deque

import numpy as np

from realtime.geometry import inv, levelled, transform
from realtime.sensors.types import CameraModel
from realtime.vision.lingbot_local import planner_request, stamped_path

from .messages import Prediction


class PathModel:
    def __init__(self, model):
        self.model = model
        model.start()
        self._waiting: deque = deque(maxlen=12)   # camera, image and time of the exposure; nobody knows yet where the robot was then

    def offer_image(self, m, cam: CameraModel, image: np.ndarray, t: float) -> None:
        self._waiting.append((cam, image, t + cam.time_offset))
        self.ask(m)

    def ask(self, m) -> None:
        """Sends the newest picture whose exposure the scans cover, if there is one that has not been sent yet. `m`: the `MapServer`."""
        p, plan, ready = m.packet, m.planner, None
        while p is not None and self._waiting and self._waiting[0][2] <= p.t:
            ready = self._waiting.popleft()
        if ready is None:
            return
        cam, image, t = ready
        s = m.poses.state_at(p.t)
        if s is None or not p.trusted or plan.goal is None or plan.path is None or len(plan.path) < 2:
            return
        route = transform(inv(m.backend.T_map_odom), np.column_stack([plan.path, np.zeros(len(plan.path))]))
        request = planner_request(levelled(s[0], p.T_imu_body, p.ground_offset), route, s[0] @ cam.T_imu_cam, plan.goal.id)
        self.model.submit(image, t, **request, session=p.session)

    def answer(self) -> Prediction | None:
        """The newest path that has not been returned yet."""
        r = self.model.poll()
        return None if r is None else Prediction(r.request["session"], stamped_path(r))
