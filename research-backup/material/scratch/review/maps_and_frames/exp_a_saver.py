"""A, child: a mapping process with a map of realistic size that writes autosaves in a thread like Mapping.step does."""
import sys, os, threading
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
out, copies, rounds = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
packets, truth = room_run()
cfg = g1.core_config()
m = MapServer(cfg)
for p in packets[:-15]: m.on_packet(p)
c = m.color.extract()
for k in range(1, copies):                       # the same room further away, to get a map of the size of a building
    m.color.load(c["xyz"] + np.float32([0, 7.3 * k, 0]), c["rgb"], c["info"], c["hits"], c["views"], c["owner"])
print("voxels", len(m.color), "keyframes", len(m.backend.keyframes), flush=True)
for r in range(rounds):
    t = time.time()
    write = m.storage(out)
    copied = time.time()
    th = threading.Thread(target=write, daemon=True); th.start(); th.join()
    print(f"autosave {r}: copy {copied - t:.2f} s, write {time.time() - copied:.2f} s", flush=True)
    for p in packets[-15 + 7 * r:][:7]: m.on_packet(p)               # the robot walks on
    print("keyframes now", len(m.backend.keyframes), flush=True)
