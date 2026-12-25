"""REPRODUCTION. The adapter process dies for 0.8 s while the robot walks and a new one starts, with the real classes: SafetySupervisor
(control process), HostClock and MotionGate (adapter process, new objects after the restart). Virtual time, no DDS, no robot:
MotionGate.evaluate only returns a decision. Compared with Case("adapter_restart", 0.8) of fault_matrix.py: operator=False."""
import numpy as np
from realtime.benchmarks.fault_matrix import CASES, RESUME
from realtime.g1_adapter.dds_source import HostClock
from realtime.g1_adapter.motion import CONFIRM_PHRASE, MotionGate, Permit
from realtime.runtime.contract import RobotState
from realtime.safety.supervisor import SafetyInput, SafetySupervisor, State

T0, DOWN = 10.0, 0.8
permit = Permit(flag=True, phrase=True, robot="simulated")
gate, motion, clock = SafetySupervisor(), MotionGate(permit), HostClock()
imu = scan = state = -np.inf
v, moved, said = 0.0, -np.inf, None
command, header = None, None
for i in range(int(25.0 / 0.005)):
    now = i * 0.005
    alive = not T0 <= now < T0 + DOWN
    if abs(now - (T0 + DOWN)) < 1e-6:                    # the new process begins
        motion, clock = MotionGate(permit), HostClock()
    if alive:
        h = clock.update(now + 1000.0, now + 0.001)       # an IMU sample of the MID-360
        imu = h if h is not None else imu
        if i % 20 == 0 and clock.to_host(now + 1000.0) is not None:
            scan = now
        state = now                                       # low state, stamped with its arrival
    if i % 4 == 0:                                        # 50 Hz
        out = gate.step(SafetyInput(now, now - scan, now - imu, np.array([0.4, 0, 0]), 0.0, velocity=np.array([v, 0, 0]), robot_state_age=now - state))
        if gate.state is State.READY and 3 < now < 9:
            gate.arm(now)
        command, header = out.command, {"t": now, "state": out.state.value}
        d = None
        if alive:
            d = motion.evaluate(now, command, header, RobotState(t=state, fsm_id=500, remote_t=now))
            if d.live:
                v, moved = float(d.velocity[0]), now
            elif gate.state is not State.ACTIVE or "start_latched" in d.reasons:
                v = 0.0
        if now - moved > 0.4:
            v = 0.0                                       # watchdog of the robot
        say = (out.state.value, out.reasons, None if d is None else tuple(d.reasons), v > 0)
        if say != said and now > 9.9:
            print(f"{now:6.2f} s  control: {out.state.value:8s}{str(list(out.reasons)):52s} adapter: {'dead' if d is None else 'live' if d.live else str(d.reasons):60s} robot {'walks' if v > 0 else 'stands'}")
        said = say
c = next(c for c in CASES if c.name == "adapter_restart:0.8")
print(f"\nfault_matrix: {c.name} operator={c.operator}, commands pass again within {RESUME} s after the end of the fault.")
print("ARCHITECTURE.md section 7: adapter process exits -> 'duration' stops the robot; latched after the restart (line 266).")
print("Real classes: an operator is needed." if gate.state is State.LATCHED or motion.latched else "Real classes: no operator is needed.")
