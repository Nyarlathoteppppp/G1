"""How long the mapping loop is held up by the camera monitor. A second process writes the recorded packets (10 Hz) and images
(W x H at RATE) into the shared memory at wall-clock pace, the real `Mapping` reads them.
usage: gil.py feed PREFIX PKL W H RATE | gil.py map PREFIX PKL W H SECONDS off|watch"""
import json, os, pickle, subprocess, sys, threading, time
import cv2
import numpy as np
from realtime.config import g1
from realtime.runtime import contract
from realtime.runtime.messages import ScanPacket

def feed(prefix, pkl, w, h, rate):
    d = pickle.load(open(pkl, "rb"))
    scans = [(e[1], e[2]) for e in d["log"] if e[0] == "scan"]
    raw = [(e[1], e[2], e[3]) for e in d["log"] if e[0] == "image"]
    rng = np.random.default_rng(0)
    images = [(a, t, cv2.resize(im, (w, h), interpolation=cv2.INTER_LINEAR)) for a, t, im in raw[:]] if w * h <= 1280 * 720 else None
    odom = contract.ring(contract.ODOM, True, prefix)
    slot = contract.slot(contract.IMAGE.format(0), True, 3 * w * h, prefix)
    print("ready", flush=True)
    sys.stdin.readline()
    # stamps are moved to the present
    t0 = scans[0][0]
    begin = time.monotonic() + 0.2
    shift = begin - t0
    from realtime.runtime.messages import unpack
    events = [(a, 0, k) for k, (a, _) in enumerate(scans)]
    # RATE images per second, each one a recorded image with its own stamp + a small step
    out, period = [], 1.0 / rate
    t = raw[0][0]
    k = 0
    while t < scans[-1][0]:
        while k + 1 < len(raw) and raw[k + 1][0] <= t:
            k += 1
        out.append((t, 1, (k, raw[k][1] + (t - raw[k][0]))))
        t += period
    events = sorted(events + out, key=lambda e: (e[0], e[1]))
    cache = {}
    last_k = -1
    for a, kind, x in events:
        due = a + shift
        d_ = due - time.monotonic()
        if d_ > 0:
            time.sleep(d_)
        if kind == 0:
            b = scans[x][1]
            p = ScanPacket.read(b.copy())
            p.t += shift
            tr = p.trajectory.copy(); tr[:, 0] += shift; p.trajectory = tr
            odom.write(p.buffer())
        else:
            k, t = x
            if images is not None:
                im = images[k][2]
            else:
                if k != last_k:
                    big, last_k = cv2.resize(raw[k][2], (w, h), interpolation=cv2.INTER_LINEAR), k
                im = big
            slot.write(im, t=t + shift, exposure=0.0, brightness=0.0, camera="forward", sent=time.monotonic())
    time.sleep(0.5)
    print("done", flush=True)
    sys.stdin.readline()
    odom.close(), slot.close()

def run(prefix, pkl, w, h, seconds, mode, rate):
    from realtime.runtime.processes import Mapping
    child = subprocess.Popen([sys.executable, __file__, "feed", prefix, pkl, str(w), str(h), str(rate)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    assert child.stdout.readline().strip() == "ready"
    cam = g1.forward_camera(w, h)
    m = Mapping(g1.core_config(), {0: cam}, prefix=prefix, monitor=mode)
    child.stdin.write("go\n"); child.stdin.flush()
    steps, packets, imgs = [], [], []
    on_packet, offer = m.map.on_packet, m.map.offer_image
    def packet(p):
        a, c = time.perf_counter(), time.thread_time()
        r = on_packet(p)
        packets.append((time.perf_counter() - a, time.thread_time() - c))
        return r
    def image(*x, **kw):
        a, c = time.perf_counter(), time.thread_time()
        r = offer(*x, **kw)
        imgs.append((time.perf_counter() - a, time.thread_time() - c))
        return r
    m.map.on_packet, m.map.offer_image = packet, image
    end = time.monotonic() + seconds
    cpu0 = time.process_time()
    t_start = time.monotonic()
    while time.monotonic() < end:
        a, c = time.perf_counter(), time.thread_time()
        busy = m.step()
        w_, c_ = time.perf_counter() - a, time.thread_time() - c
        steps.append((w_, c_))
        if not busy:
            time.sleep(0.003)
    cpu = time.process_time() - cpu0
    s = m.lat.summary()
    st = m.status()
    m.close()
    child.stdin.write("bye\n"); child.stdin.flush(); child.wait(10)
    q = lambda v: [round(1e3 * float(x), 1) for x in np.percentile(v, [50, 95, 99, 100])]
    steps, packets, imgs = map(np.array, (steps, packets, imgs))
    print(json.dumps({"mode": mode, "size": [w, h], "rate": rate, "cpu_share": round(cpu / (time.monotonic() - t_start), 3), "steps": len(steps),
        "step_wall_ms": q(steps[:, 0]), "step_wait_ms": q(steps[:, 0] - steps[:, 1]),
        "on_packet_wall_ms": q(packets[:, 0]), "on_packet_cpu_ms": q(packets[:, 1]), "on_packet_wait_ms": q(packets[:, 0] - packets[:, 1]),
        "offer_image_wall_ms": q(imgs[:, 0]), "offer_image_wait_ms": q(imgs[:, 0] - imgs[:, 1]),
        "scan_to_map": s["stages_ms"].get("scan_to_map"), "camera_monitor": s["stages_ms"].get("camera_monitor"), "scans": st["scans"], "lost": st["lost_scans"],
        "cameras": {k: {x: v.get(x) for x in ("state", "keyframes", "replaced", "cpu_s", "problem")} for k, v in st.get("cameras", {}).items()}, "events": s["events"]}), flush=True)

if __name__ == "__main__":
    a = sys.argv
    if a[1] == "feed":
        feed(a[2], a[3], int(a[4]), int(a[5]), float(a[6]))
    else:
        run(a[2], a[3], int(a[4]), int(a[5]), float(a[6]), a[7], float(a[8]))
