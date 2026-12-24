"""Names, layouts and units of the data exchanged between the processes of the runtime.

The robot-facing process (CycloneDDS 0.10.x), the control process, the mapping process and the model workers only
share this file and `channels.py`. Neither imports the compiled core or DDS, so every process can live in
its own Python environment.

Time is always `time.monotonic()` of the host, which is common to all processes. Sensor stamps are
converted to it with `synchronization.clock.ClockEstimator` in the process that receives the sensor.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

from .channels import SharedLatest, SharedRing

PREFIX = "g1rt_"

# Rings: complete data, header values in this order.
IMU = "imu"            # float64 (k, 7): t, gyro xyz [rad/s], specific force xyz [m/s^2], LiDAR IMU frame; header: arrival
SCAN = "scan"          # float32 (n, 4): x, y, z [m] in the LiDAR frame, seconds after t0; header: t0, t_end, arrival
# Latest-only slots.
IMAGE = "image_{}"     # uint8 (h, w, 3) BGR; header: t (middle of the exposure), exposure, brightness, camera
NEAR = "near"          # float32 (n, 3): what a depth camera sees in front of the feet [m], LiDAR IMU frame at t; header: t, lens (its place in that
                       # frame), arrival, camera. One camera at most.
ROBOT = "robot"        # float32 (29,): joint positions; header: RobotState
COMMAND = "command"    # float64 (3,): vx, vy, wz in the body frame; header: CommandHeader
ADAPTER = "adapter"    # float64 (0,): header: AdapterStatus
# Between the control process and the mapping process, encoded by `messages.py`: uint8 (n,), no header.
ODOM = "odom"          # ring of ScanPacket
REPORT = "report"      # slot, Report
GUIDANCE = "guidance"  # slot, Guidance
PREDICTION = "prediction"  # slot, Prediction

MAX_POINTS = 60_000
CAPACITY = {
    IMU: (2048, 7 * 8 * 16),
    SCAN: (24, MAX_POINTS * 16),
    ODOM: (24, 3 << 20),       # more than two seconds, so that a loop closure in the mapping process loses nothing
}
SLOT_BYTES = {REPORT: 1 << 16, GUIDANCE: 1 << 20, PREDICTION: 1 << 14, IMAGE: 1920 * 1080 * 3, NEAR: 1 << 18}


@dataclass
class RobotState:
    """What the robot reports about itself. Unknown values stay None."""
    t: float = 0.0                       # arrival of the newest low-state message
    fsm_id: int | None = None            # locomotion state machine, walking only in 500, 501, 801
    fsm_mode: int | None = None
    mode_machine: int | None = None      # hardware variant
    remote_t: float | None = None        # last valid remote-control frame
    remote_active: bool = False          # a stick or button is used: the operator takes over
    estop: bool = False                  # L2+B on the remote or a software emergency stop input
    quat_xyzw: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 1.0])   # pelvis IMU
    gyro: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    battery: float | None = None


@dataclass
class CommandHeader:
    """Array of the slot: vx, vy [m/s], wz [rad/s] in the body frame, float64. Written in every cycle of the safety gate, armed or not:
    an old command means that the control process hangs."""
    t: float                             # when the safety gate released the command
    state: str                           # state of the safety supervisor, only "active" may move the robot
    observation_age: float = 0.0


@dataclass
class AdapterStatus:
    t: float
    shadow: bool = True                  # commands are only logged
    permitted: bool = False              # to move the robot, since its start; without that the shadow mode is what somebody wanted
    reasons: list = field(default_factory=list)   # why the adapter is in shadow mode or sends zero
    sent: int = 0
    rejected: int = 0
    last_code: int | None = None         # return code of the last SetVelocity call
    rpc_ms_p50: float | None = None
    rpc_ms_p95: float | None = None


def ring(kind: str, create: bool = False, prefix: str = PREFIX) -> SharedRing:
    slots, capacity = CAPACITY[kind]
    return SharedRing(prefix + kind, slots, capacity, create)


def slot(kind: str, create: bool = False, capacity: int = 4096, prefix: str = PREFIX) -> SharedLatest:
    """A reader does not need to know the capacity."""
    return SharedLatest(prefix + kind, max(capacity, SLOT_BYTES.get(kind, 0)), create)


def write_scan(r: SharedRing, xyz: np.ndarray, rel_time: np.ndarray, t0: float, t_end: float, arrival: float) -> None:
    n = min(len(xyz), MAX_POINTS)
    a = np.empty((n, 4), np.float32)
    a[:, :3], a[:, 3] = xyz[:n], rel_time[:n]
    r.write(a, t0, t_end, arrival)


def header(x) -> dict:
    return asdict(x)
