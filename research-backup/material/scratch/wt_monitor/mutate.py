"""Runs the monitor tests against copies of the code with one line broken. Scratch only."""
import shutil, subprocess, sys, re
from pathlib import Path
SRC, DST = Path("/home/user/wt/monitor"), Path("/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/mut")
M, S, P, C, O = "realtime/runtime/camera_monitor.py", "realtime/runtime/map_server.py", "realtime/runtime/processes.py", "realtime/calibration/pairs.py", "realtime/calibration/online.py"
MUT = {
 "loop waits for the thread": (M, "                if k == oldest:\n                    with self.lat.span", "                if k == oldest:\n                    self._cv.acquire()\n                    with self.lat.span"),
 "keeps every image": (M, "self.waiting: deque = deque(maxlen=4)", "self.waiting: deque = deque()"),
 "scans are never dropped": (M, "while self._scans[0].t < p.t - 2 * self.cfg.span - 0.3:", "while False:"),
 "oldest input first": (M, "                while c.waiting and c.waiting[0][1] + self.cfg.span <= p.t:", "                while c.job is None and c.waiting and c.waiting[0][1] + self.cfg.span <= p.t:"),
 "moving points used": (M, "(np.delete(p.points, p.moving, 0) if len(p.moving) else p.points)", "p.points"),
 "gap ignored": (M, "        if gap:\n", "        if False:\n"),
 "scans of an untrusted phase kept": (M, "                self._scans.clear()\n                for c in", "                for c in"),
 "exception not caught": (M, "            except Exception as e:                   #", "            except ZeroDivisionError as e:                   #"),
 "no restart in a new session": (S, "            self.monitor.restart()", "            pass"),
 "adopts by default": (M, "                if self.cfg.adopt and self._may_adopt(c):", "                if self._may_adopt(c):"),
 "does not wait for a stop": (M, "and self._newest - c.t < 5.0 and self._still())", "and self._newest - c.t < 5.0)"),
 "height taken over": (M, "        T[:3, 3] -= c.up * (c.up @ (T[:3, 3] - old.T_imu_cam[:3, 3]))", "        pass"),
 "overwrites": (M, 'path.open("x").close()', 'path.open("w").close()'),
 "unreadable file ends it": (M, "            except Exception as e:\n                c.problem", "            except ZeroDivisionError as e:\n                c.problem"),
 "no warning": (M, "        if found and not c.warned and c.t - c.since >= cfg.warn_after:", "        if False:"),
 "warns again and again": (M, "        if found and not c.warned and c.t - c.since >= cfg.warn_after:", "        if found and c.t - c.since >= cfg.warn_after:"),
 "unsettled estimates count": (M, "        elif tracker.settled and (rot", "        elif True and (rot"),
 "vague estimate takes the alarm back": (M, "        elif not tracker.settled or s_rot > cfg.max_rotation or s.sigma[6] > cfg.max_time:\n", "        elif not tracker.settled:\n"),
 "alarm flickers": (M, '        ease = 0.7 if c.found == "moved" else 1.0', "        ease = 1.0"),
 "lost tracker is kept": (M, "        if tracker.lost and c.t - c.begun >= cfg.patience:", "        if False:"),
 "no patience": (M, "        if tracker.lost and c.t - c.begun >= cfg.patience:", "        if tracker.lost:"),
 "changes not noted": (M, "            c.changes.append(c.t)", "            pass"),
 "adopted model not used": (M, "            return c.use\n", "            return cam\n"),
 "used for all": (M, "            c.use, c.found, c.warned = cam, None, False", "            c.found, c.warned = None, False"),
 "not in the status": (P, '            seen["cameras"] = m.monitor.status()', "            pass"),
 "thread outlives the process": (P, "            self.map.monitor.close()", "            pass"),
 "off does not switch it off": (P, 'if self.cameras and monitor != "off":', "if self.cameras:"),
 "thread not started": (P, '            self.map.watch_cameras(monitor == "adopt", camera_files).start()', '            self.map.watch_cameras(monitor == "adopt", camera_files)'),
}
only = sys.argv[1:]
for name, (f, a, b) in MUT.items():
    if only and not any(o in name for o in only): continue
    shutil.rmtree(DST, ignore_errors=True); DST.mkdir()
    shutil.copytree(SRC / "realtime", DST / "realtime", ignore=shutil.ignore_patterns("__pycache__"))
    p = DST / f; s = p.read_text()
    assert s.count(a) == 1, (name, s.count(a))
    p.write_text(s.replace(a, b))
    r = subprocess.run(["timeout", "150", "bash", "/tmp/claude-0/s/952302915169/scratchpad/wt_test.sh", str(DST), "realtime/tests/test_camera_monitor.py"], capture_output=True, text=True)
    failed = re.findall(r"^(?:FAILED|ERROR) \S+::(\S+)", r.stdout, re.M)
    print(f"{name:36s} {'NOT NOTICED' if not failed and r.returncode == 0 else ''} {failed or r.returncode}", flush=True)
shutil.rmtree(DST, ignore_errors=True)
