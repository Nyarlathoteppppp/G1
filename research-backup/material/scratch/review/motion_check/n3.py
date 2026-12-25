"""A far but finite goal: does a cancel get through, how long is the guidance silent, what stays behind. Real sockets and slots."""
import sys, resource; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review/motion_check")
from common import *
resource.setrlimit(resource.RLIMIT_AS, (6 << 30, 6 << 30))
ps, _ = packets(8.0)
rss = lambda: round(int(open("/proc/self/statm").read().split()[1]) * 4096 / 1e6)
for far in ((100.0, 0.0), (300.0, 300.0)):
    odom = Odom(); m = Mapping(g1.core_config(), prefix=P)
    for p in ps[:20]: odom.write(p); m._next_background = 0; m.step()
    m.map.planner.go_to([5.0, 0.0]); m._next_background = 0; m.step()
    r, stop = Runner(m), threading.Event()
    def pump():
        k = 20
        while not stop.is_set(): odom.write(ps[min(k, len(ps) - 1)]); k += 1; time.sleep(0.1)
    t = threading.Thread(target=pump, daemon=True); t.start(); time.sleep(0.5)
    slot = contract.slot(contract.GUIDANCE, prefix=P); a0 = rss()
    a = say("mapping", {"do": "goto", "x": far[0], "y": far[1]}); t0 = time.monotonic(); time.sleep(0.3)
    c = say("mapping", {"do": "cancel"}); t1 = time.monotonic() - t0
    longest, last, end = 0.0, time.monotonic(), time.monotonic() + 40
    while time.monotonic() < end:
        g = slot.read()
        if g is not None:
            now = time.monotonic(); longest = max(longest, now - last); last = now
            if Guidance.read(g[1]).goal is None: break
        time.sleep(0.005)
    lost0 = m.odom.channel.lost
    print(f"goto {far} -> {a}; cancel 0.3 s later -> {c!r} after {t1:.1f} s; goal really gone {time.monotonic() - t0:.1f} s after the goto; scans lost {lost0}; memory {a0} -> {rss()} MB; grid {m.map.grid.state.shape}")
    b = say("mapping", {"do": "goto", "x": 3.0, "y": 0.5}, 60.0); time.sleep(6.0)
    n0 = m.odom.channel.lost; k0 = m.map.scan_count; time.sleep(5.0)
    print(f"   then a normal goal (3, 0.5): {b}; in 5 s {m.map.scan_count - k0} scans taken in and {m.odom.channel.lost - n0} lost (50 were sent), error {r.error!r}, load {os.getloadavg()[0]:.1f}")
    stop.set(); t.join(); r.end(); slot.close(); m.close(); odom.close()
clean()
