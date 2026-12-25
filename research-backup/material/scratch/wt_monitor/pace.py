"""Replays a recorded run into the mapping half at the speed of the clock and times every call of its loop. Scratch only.
pace.py FILE MODE SECONDS [--scale S] [--nice N] [--switch S]"""
import argparse, json, os, pickle, resource, threading, time, zlib
import cv2, numpy as np
from realtime.config import g1
from realtime.runtime.map_server import MapServer
from realtime.runtime.messages import ScanPacket
from realtime.sensors.camera_file import named_camera
from realtime.sensors.camera_utils import scaled
ap = argparse.ArgumentParser()
ap.add_argument("file"); ap.add_argument("mode"); ap.add_argument("seconds", type=float); ap.add_argument("--scale", type=float, default=1.0)
ap.add_argument("--nice", type=int, default=10); ap.add_argument("--at", type=float, default=0.0, help="wall time to start at"); ap.add_argument("--from", dest="start", type=float, default=0.0)
ap.add_argument("--opencv", type=int, default=0); ap.add_argument("--switch", type=float, default=0.0)
a = ap.parse_args()
import sys
if a.switch: sys.setswitchinterval(a.switch)
if a.opencv: cv2.setNumThreads(a.opencv)
f = open(a.file, "rb"); events = []
while True:
    try: e = pickle.load(f)
    except EOFError: break
    if e[0] == "end": end = e[1]; break
    if e[1] > a.start + a.seconds: 
        continue
    if e[1] < a.start: continue
    if e[0] == "packet": e = ("packet", e[1], ScanPacket.read(np.frombuffer(zlib.decompress(e[2]), np.uint8)))
    if e[0] == "image" and a.scale != 1: e = (*e[:3], cv2.resize(e[3], None, fx=a.scale, fy=a.scale, interpolation=cv2.INTER_LINEAR))
    events.append(e)
cam = scaled(named_camera(end["camera"], end["size"]), a.scale)
m = MapServer(g1.core_config())
if a.mode != "off":
    m.watch_cameras().start()
while time.time() < a.at: time.sleep(0.01)
T = {"packet": [], "image": [], "background": [], "late": [], "packet_waiting": []}
waits = T["packet_waiting"]
t0, s0 = time.monotonic(), events[0][1]
cpu0, th0 = time.process_time(), time.thread_time()
for e in events:
    due = t0 + e[1] - s0
    while (w := due - time.monotonic()) > 0: time.sleep(min(w, 0.003))
    T["late"].append(time.monotonic() - due)
    w, c = time.perf_counter(), time.thread_time()
    if e[0] == "packet": m.on_packet(e[2])
    elif e[0] == "image": m.offer_image(0, cam, e[3], e[2])
    else: m.background(e[1])
    w = time.perf_counter() - w
    T[e[0]].append(w)
    if e[0] == "packet": waits.append(w - (time.thread_time() - c))
wall = time.monotonic() - t0
cpu, th = time.process_time() - cpu0, time.thread_time() - th0
q = {k: [round(1e3 * float(v), 2) for v in (*np.percentile(x, [50, 95, 99]), max(x))] for k, x in T.items()}
out = {"mode": a.mode, "switch": a.switch, "scale": a.scale, "nice": a.nice, "wall_s": round(wall, 1), "loop_cpu": round(th / wall, 3), "other_threads_cpu": round((cpu - th) / wall, 3), "rss_mb": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024),
       **q, "load": os.getloadavg()[0]}
if m.monitor is not None:
    s = m.monitor.status()["0"]; m.monitor.close()
    out |= {"keyframes": s["keyframes"], "replaced": s["replaced"], "cpu_ms": round(1e3 * s["cpu_s"] / max(1, s["keyframes"]), 1), "monitor_ms": m.lat.table().split("camera_monitor")[1].split("\n")[0].split() if "camera_monitor" in m.lat.table() else None, "state": s["state"], "said": s["finding"]}
print(json.dumps(out), flush=True)
