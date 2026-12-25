"""Finding 0: `python -m realtime.simulation.live_robot office` next to a running stack. Everything under an own prefix. The adapter's real
MotionGate and SportSink are behind the command slot, with a port that only writes calls down (no DDS, no robot)."""
import sys; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
import os, subprocess, threading, time, json
import numpy as np
from stack2 import Stack, contract, ask
from realtime.g1_adapter.motion import MotionGate, Permit, SportSink
from realtime.runtime.contract import RobotState
P = f"mchkf{os.getpid()}_"

class Port:                                           # stands for the RPC of the robot
    def __init__(self): self.calls = []
    def set_velocity(self, vx, vy, w, duration): self.calls.append((time.monotonic(), vx, vy, w)); return 0

class Chain:
    """The loop of g1_adapter.Adapter.step with a robot that stands in walking mode, its remote on and untouched."""
    def __init__(self, prefix):
        from realtime.runtime.links import Link
        self.gate, self.port = MotionGate(Permit(True, True, "stub")), Port()
        self.sink = SportSink(self.port).start(); self.link = Link(contract.COMMAND, prefix=prefix)
        self.stop, self.why, self.log = threading.Event(), None, []
        self.t = threading.Thread(target=self.run, daemon=True); self.t.start()
    def run(self):
        h = c = None
        while not self.stop.wait(0.01):
            m = self.link.read()
            if m is not None: h, c = m
            now = time.monotonic()
            d = self.gate.evaluate(now, c, h, RobotState(t=now, fsm_id=801, remote_t=now))
            self.sink.drive(d.velocity, now) if d.live else self.sink.stop()
            if d.reasons != self.why: self.why = list(d.reasons); self.log.append((time.monotonic(), "LIVE" if d.live else ",".join(d.reasons)))
    def moving(self): return [c for c in self.port.calls if max(map(abs, c[1:])) > 1e-3]
    def close(self): self.stop.set(); self.t.join(); self.sink.close(); self.link.close()

s = Stack(P); live = None
try:
    ch = Chain(P)
    s.until("mapping", {"do": "status"}); time.sleep(6.0)
    st = s.ask("control", {"do": "status"}); print(f"[{s.now():.1f}] stack runs, supervisor {st.get('safety', st)}; adapter chain: {ch.log[-1][1]}; movements sent {len(ch.moving())}", flush=True)
    t0 = time.monotonic(); base = s.now()
    live = subprocess.Popen([sys.executable, "-m", "realtime.simulation.live_robot", "office", "--duration", "60", "--prefix", P], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(f"[{base:.1f}] live_robot started (default arguments apart from the prefix)", flush=True)
    while time.monotonic() - t0 < 60 and live.poll() is None:
        time.sleep(0.2)
        mv = ch.moving()
        if mv and time.monotonic() - mv[0][0] > 5.0: break
    mv = ch.moving()
    print("adapter chain over time:", [(round(t - t0, 1), w) for t, w in ch.log][-8:])
    if mv:
        v = np.array(mv); print(f"first movement sent to the port {mv[0][0] - t0:.1f} s after the start of live_robot; {len(mv)} movements in 5 s, fastest {np.abs(v[:,1:]).max(0).round(2).tolist()}")
    else: print("no movement was sent")
    print("supervisor / command changes:", s.changes(base)[:12])
finally:
    if live is not None and live.poll() is None:
        live.terminate()
        try: out = live.communicate(timeout=15)[0]
        except subprocess.TimeoutExpired: live.kill(); out = live.communicate()[0]
        for l in out.splitlines():
            if l.startswith("{"): print("live_robot events:", json.loads(l)["events"][:12])
    elif live is not None: print("live_robot ended by itself:", live.returncode, live.communicate()[0][-600:])
    for l in s.out[:12]: print("   app:", l)
    ch.close(); s.close()
