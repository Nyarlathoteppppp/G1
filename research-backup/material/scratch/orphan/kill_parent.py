"""Simulated robot, real processes: the parent program is killed with SIGKILL while the robot walks. When do the commands end?"""
import json, os, signal, subprocess, sys, time
sys.path.insert(0, "/home/user/G1")
import numpy as np
from realtime.runtime import contract
from realtime.runtime.links import Link
prefix = "orphan_"
code = "import sys; sys.path.insert(0, '/home/user/G1'); sys.argv = ['app', 'run', '--sim', 'office', '--duration', '80', '--prefix', 'orphan_']; import runpy; runpy.run_module('realtime.runtime.app', run_name='__main__')"
p = subprocess.Popen([sys.executable, "-I", "-c", code], env={**os.environ, "OMP_NUM_THREADS": "1"})
link, start, killed, last, n = Link(contract.COMMAND, prefix=prefix), time.monotonic(), None, None, 0
moving = 0
while time.monotonic() - start < 75:
    m = link.read()
    now = time.monotonic()
    if m is not None:
        h, c = m
        go = h["state"] == "active" and np.abs(c).max() > 0.05
        moving += go
        if killed is None and moving > 100:
            p.send_signal(signal.SIGKILL); killed = now
            print(f"killed at {now - start:.1f} s, command {np.round(c, 2)}", flush=True)
        elif killed is not None and go:
            last, n = now, n + 1
    if killed is not None and now - killed > 6:
        break
    time.sleep(0.004)
p.wait()
left = subprocess.run(["pgrep", "-af", "prefix orphan_"], capture_output=True, text=True).stdout
print(f"commands after the kill: {n}, the last one {0 if last is None else last - killed:.3f} s later; processes left: {left.count(chr(10))}")
print(left[:600]); print([f for f in os.listdir("/dev/shm") if f.startswith("orphan_")])
