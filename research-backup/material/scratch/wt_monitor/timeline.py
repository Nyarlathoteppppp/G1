"""When does the synthetic room settle, warn, adopt? python timeline.py STOP END ADOPT_AFTER"""
import sys, time
import numpy as np
import realtime.tests.test_camera_monitor as T
stop, end, after = map(float, sys.argv[1:4])
T.STOP, T.END = stop, end
t0 = time.process_time()
rec = T.recording.__wrapped__() if hasattr(T.recording, "__wrapped__") else T.recording._fixture_function()
print("recording", round(time.process_time() - t0, 1), "s cpu")
for name, cam in (("right", T.TRUE.apply(T.CAMERA)), ("wrong", T.WRONG)):
    t0 = time.process_time()
    seen = []
    J = T.CameraMonitor._judge
    def judge(self, k, c):
        J(self, k, c)
        seen.append((c.t, c.status.health.value, c.tracker.settled if c.tracker else None, c.found, c.since))
    T.CameraMonitor._judge = judge
    m, said, used = T.replay(rec, cam, T.MonitorConfig(adopt=True, adopt_after=after))
    T.CameraMonitor._judge = J
    print(name, round(time.process_time() - t0, 1), "s cpu", said, {k: v for k, v in m.status()["0"].items() if k in ("state", "deviation", "sigma")})
    print("   settled", next((s[0] for s in seen if s[2]), None), "converged", next((s[0] for s in seen if s[1] == "converged"), None), "found", next((s[0] for s in seen if s[3]), None))
