"""P: the real mapping process ends by a Python exception, or by SIGKILL. What does its successor know?"""
import subprocess, sys, os, time, shutil, signal, threading
from pathlib import Path
D = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, D)
from common import *
from realtime.runtime import contract
from realtime.runtime.links import Link, ask
from realtime.runtime.messages import Report
r2, truth2 = cached("room_r2", None)
work = Path(D) / "p"; shutil.rmtree(work, ignore_errors=True); work.mkdir()

def send_raw(PRE):                               # a request that is no dictionary: any uncaught error of the loop would do
    import socket, json
    own = f"/dev/shm/{PRE}raw.sock"
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as s:
        s.bind(own); s.sendto(json.dumps([1]).encode(), f"/dev/shm/{PRE}mapping.sock")
    os.unlink(own)

def trial(how):
    PRE = f"rvmf{os.getpid()}{how[0]}_"
    live = work / how
    ring, report = contract.ring(contract.ODOM, True, PRE), contract.slot(contract.REPORT, True, prefix=PRE)
    report.write(Report(0.0).buffer())
    stop, k = threading.Event(), [0]
    t0 = time.monotonic()
    def robot():                                  # the control process: 10 scans per second, the odometry goes on
        while not stop.is_set():
            p = r2[min(k[0], len(r2) - 1)]; q = ScanPacket.read(p.buffer())
            q.t, q.index = time.monotonic(), k[0]; q.session = 7.0
            q.trajectory = p.trajectory + np.r_[q.t - p.t, np.zeros(13)]
            ring.write(q.buffer()); k[0] += 1; stop.wait(0.1)
    th = threading.Thread(target=robot, daemon=True); th.start()
    os.environ["RVMF_FLAG"] = flag = str(work / "flag")
    args = [sys.executable, str(Path(D) / "p_wrapper.py"), "mapping", "--prefix", PRE, "--autosave", str(live), "--autosave-period", "4"]
    g = Link(contract.GUIDANCE, prefix=PRE)
    def newest(after):
        end, last = time.monotonic() + 15, None
        while time.monotonic() < end:
            r = g.read()
            if r is not None:
                last = Guidance.read(r[1])
                if last.t > after and last.map_t > after: return last
            time.sleep(0.02)
        return last
    try:
        p = subprocess.Popen(args, stderr=subprocess.PIPE, text=True)
        time.sleep(8.0)
        ask("mapping", {"do": "goto", "x": 6.0, "y": 0.5}, 5.0, PRE)
        time.sleep(1.0)
        a = newest(time.monotonic())
        print(f"{how}: before: frame {a.frame[:6]}, goal {None if a.goal is None else a.goal.position}, localised {a.localised}, autosave {'yes' if (live / 'color.npz').exists() else 'no'}")
        if how == "sigkill": p.send_signal(signal.SIGKILL)
        elif how == "exception": open(flag, "w").close()
        else: p.terminate()
        code = p.wait(20); err = p.stderr.read().strip().splitlines()[-1:]
        print(f"   ended with code {code} {err}; slot left behind: {os.path.exists('/dev/shm/' + PRE + 'guidance')}")
        p = subprocess.Popen(args + ["--map", str(live)], stderr=subprocess.PIPE, text=True)      # what app.run does
        first = newest(time.monotonic()); print(f"   first answer of the successor: goal {None if first.goal is None else first.goal.position}, frame {'the same' if first.frame == a.frame else 'ANOTHER'}, localised {first.localised}"); time.sleep(4.0)
        b = newest(time.monotonic())
        print(f"   successor: frame {b.frame[:6]} ({'the same' if b.frame == a.frame else 'ANOTHER'}), goal {None if b.goal is None else b.goal.position}, localised {b.localised}")
        try: print("   goto 6 0.5 ->", ask("mapping", {"do": "goto", "x": 6.0, "y": 0.5}, 5.0, PRE))
        except Exception as e: print("   goto:", repr(e))
        p.terminate(); p.wait(20)
    finally:
        stop.set(); th.join()
        if p.poll() is None: p.kill()
        g.close(); ring.close(); report.close()
        for f in Path("/dev/shm").glob(PRE + "*"): f.unlink()
for how in ("sigkill", "exception", "term"): trial(how)
