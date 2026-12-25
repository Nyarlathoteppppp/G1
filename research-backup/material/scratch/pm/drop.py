"""The real processes with the stand-in model behind a simulated radio link that falls silent for a while. drop.py PORT BEGIN:SECONDS[,...] [inference s]"""
import json, subprocess, sys, threading, time
import numpy as np
sys.path.insert(0, "/home/user/G1")
from realtime.runtime import contract
from realtime.runtime.links import Link, ask
from realtime.runtime.messages import Prediction
from realtime.simulation.network import Relay

port, gaps, infer = int(sys.argv[1]), [tuple(map(float, g.split(":"))) for g in sys.argv[2].split(",")], float(sys.argv[3]) if len(sys.argv) > 3 else 0.3
prefix = f"drop{port}_"
py = "/home/user/venvs/rt/bin/python"
host = subprocess.Popen([py, "-m", "realtime.vision.remote", "realtime.vision.lingbot_local:route_model", "--args", json.dumps({"delay": infer}), "--port", str(port)], stdout=subprocess.PIPE, text=True)
print(host.stdout.readline().strip())
with Relay(("127.0.0.1", port), delay=0.01, rate=2.5e6) as wifi:                    # 10 ms each way, 20 Mbit/s
    run = subprocess.Popen([py, "-m", "realtime.runtime.app", "run", "--sim", "office", "--camera", "forward", "--prefix", prefix, "--duration", str(max(b + s for b, s in gaps) + 12),
                            "--path-model", "tcp://%s:%d" % wifi.address], stdout=subprocess.PIPE, text=True)
    lines = []
    threading.Thread(target=lambda: lines.extend(run.stdout), daemon=True).start()
    paths, commands = Link(contract.PREDICTION, prefix=prefix), Link(contract.COMMAND, prefix=prefix)
    start = time.monotonic(); got = []; cmd = []; states = []; asked = 0.0
    while run.poll() is None:
        now = time.monotonic() - start
        wifi.down = any(b <= now < b + s for b, s in gaps)
        if (m := paths.read()) is not None:
            p = Prediction.read(m[1]); got.append((now, time.monotonic() - p.path.t_obs))
        if (m := commands.read()) is not None:
            cmd.append((now, *np.ravel(m[1])[:3]))
        if now - asked > 0.5 and now > 6:
            asked = now
            try:
                s = ask("mapping", {"do": "status"}, 0.5, prefix)
                states.append((round(now, 1), s["path_model"]["state"], s["path_model"]["restarts"]))
            except Exception:
                pass
        time.sleep(0.004)
host.terminate(); host.wait()
got, cmd = np.array(got), np.array(cmd)
print("answers", len(got), "age p50/p95/max", np.percentile(got[:, 1], [50, 95, 100]).round(3), "longest pause without a drop",
      round(max(float(np.diff(got[:, 0]).max(where=~np.array([any(b - 0.1 < x < b + s + 3 for b, s in gaps) for x in got[1:, 0]]), initial=0.0)), 0.0), 2))
for b, s in gaps:
    before, after = got[got[:, 0] < b + 0.05], got[got[:, 0] > b + 0.05]
    c = cmd[(cmd[:, 0] > b) & (cmd[:, 0] < b + s)]
    first = f"{after[0, 0] - b - s:.2f} s after its end" if len(after) else "never"
    print(f"drop at {b} for {s} s: last answer {b - before[-1, 0]:.2f} s before it, first one {first}; "
          f"commands that move the robot meanwhile {np.mean(np.abs(c[:, 1:]).max(1) > 0.05):.2f} of {len(c)}")
print("forward speed and turn per second", [(int(k), *np.abs(cmd[(cmd[:, 0] >= k) & (cmd[:, 0] < k + 1)][:, [1, 3]]).mean(0).round(2)) for k in range(4, int(cmd[-1, 0]))])
print("states", [x for i, x in enumerate(states) if i == 0 or x[1:] != states[i - 1][1:]])
print("".join(lines)[:900])
