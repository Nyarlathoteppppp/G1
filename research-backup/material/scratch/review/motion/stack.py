"""Streams synthetic sensor data of a standing robot into the real processes of `app run` and watches what they publish."""
import json, os, signal, subprocess, sys, threading, time
import numpy as np
from realtime.runtime import contract
from realtime.runtime.links import Link, ask
from realtime.runtime.messages import Guidance, Report
from realtime.simulation.synthetic import walk
from realtime.simulation.world import World

def room():
    w = World(name="room")
    w.floor(-4, -3, 14, 4).wall(-4, -3, 14, -3).wall(-4, 4, 14, 4).wall(-4, -3, -4, 4).wall(14, -3, 14, 4)
    w.box(2, -2.2, 0, 3, -1.4, 1.1).box(6, 2.0, 0, 6.5, 3.2, 1.8).cylinder(9, -1.6, 0, 0.3, 1.5)
    return w

class Sensors:
    """Loops 10 s of a standing robot. `lidar`, `imu_on`: switches for outages."""
    def __init__(self, prefix, seed=3, points=5000):
        self.data = walk(room(), 11.3, speed=0.5, stand=1000.0, seed=seed, points=points)
        self.imu, self.scan = contract.ring(contract.IMU, True, prefix), contract.ring(contract.SCAN, True, prefix)
        self.adapter = contract.slot(contract.ADAPTER, True, prefix=prefix)
        self.lidar = self.imu_on = True
        self.stop = threading.Event()
        self.t = threading.Thread(target=self.run, daemon=True); self.t.start()
    def run(self):
        d, L, a = self.data, 10.0, 1.0
        rows = d.imu[(d.imu[:, 0] >= a) & (d.imu[:, 0] < a + L)]
        scans = [s for s in d.scans if a < s.t_end <= a + L + 1e-6]
        base, n, i, k, next_adapter = time.monotonic() - a + 0.1, 0, 0, 0, 0.0
        while not self.stop.wait(0.004):
            now = time.monotonic()
            while True:
                shift = base + n * L
                j = int(np.searchsorted(rows[:, 0], now - shift))
                if j > i:
                    b = rows[i:j].copy(); b[:, 0] += shift; i = j
                    if self.imu_on:
                        for q in range(0, len(b), 16): self.imu.write(b[q:q + 16], now)
                while k < len(scans) and scans[k].t_end + shift + 0.012 <= now:
                    s = scans[k]; k += 1
                    if self.lidar: contract.write_scan(self.scan, s.xyz, s.rel_time, s.t0 + shift, s.t_end + shift, now)
                if i >= len(rows) and k >= len(scans): n, i, k = n + 1, 0, 0
                else: break
            if now >= next_adapter:
                next_adapter = now + 0.1
                self.adapter.write(np.zeros(0), **contract.header(contract.AdapterStatus(now, True, ["test"])))
    def close(self):
        self.stop.set(); self.t.join()
        for c in (self.imu, self.scan, self.adapter): c.close()

class Stack:
    def __init__(self, prefix, *args, lines=None):
        self.p, self.t0, self.out = prefix, time.monotonic(), []
        try: os.setpriority(os.PRIO_PROCESS, 0, -12)
        except OSError as e: print('no priority', e)
        self.sensors = Sensors(prefix)
        self.t0 = time.monotonic()
        self.process = subprocess.Popen([sys.executable, "-u", "-m", "realtime.runtime.app", "run", "--prefix", prefix, "--no-robot-state", *args],
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        threading.Thread(target=self._read, daemon=True).start()
        self.command = Link(contract.COMMAND, prefix=prefix)
        self.trace = []                       # (time, state, vx, vy, wz) of every new command
        self._halt = threading.Event()
        threading.Thread(target=self._watch, daemon=True).start()
    def _read(self):
        for l in self.process.stdout:
            self.out.append((time.monotonic() - self.t0, l.rstrip()))
    def _watch(self):
        last = None
        while not self._halt.wait(0.01):
            m = self.command.read()
            if m is None: continue
            h, c = m
            if h["t"] != last:
                last = h["t"]; self.trace.append((h["t"] - self.t0, h["state"], *np.round(c, 3)))
    def now(self): return time.monotonic() - self.t0
    def ask(self, to, message, timeout=2.0): return ask(to, message, timeout, self.p)
    def until(self, to, message, timeout=40.0, period=0.1):
        t0, err = time.monotonic(), None
        while time.monotonic() - t0 < timeout:
            try:
                a = self.ask(to, message)
                if a.get("ok"): return a
                err = a
            except (OSError, TimeoutError) as e: err = repr(e)
            time.sleep(period)
        raise RuntimeError(f"never: {message} {err}")
    def children(self):
        """pid of the processes that this stack has started, by the first word after the module name."""
        out = {}
        for pid in filter(str.isdigit, os.listdir("/proc")):
            try:
                if int(open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[1]) == self.process.pid:
                    a = open(f"/proc/{pid}/cmdline").read().split("\0")
                    out[a[a.index("realtime.runtime.app") + 1]] = int(pid)
            except (OSError, ValueError): pass
        return out
    def guidance(self):
        s = contract.slot(contract.GUIDANCE, prefix=self.p); m = s.read(); s.close()
        return Guidance.read(m[1])
    def changes(self, since=0.0):
        """Trace compressed to changes of the state or of 'moving'."""
        out, last = [], None
        for t, s, *c in self.trace:
            k = (s, bool(np.any(np.abs(c) > 1e-3)))
            if t >= since and k != last: out.append((round(t, 2), s, [float(v) for v in c]))
            last = k
        return out
    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try: self.process.wait(25)
            except subprocess.TimeoutExpired: os.killpg(self.process.pid, signal.SIGKILL); self.process.wait()
        self._halt.set(); time.sleep(0.05); self.command.close(); self.sensors.close()
        for f in os.listdir("/dev/shm"):
            if f.startswith(self.p): os.unlink("/dev/shm/" + f)
