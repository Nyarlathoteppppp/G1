"""Other degenerate inputs of the stored-map path."""
import shutil, sys, os, traceback, resource
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
resource.setrlimit(resource.RLIMIT_AS, (5 << 30, 5 << 30))
packets, truth = room_run(); hall, _ = cached("hall", None)
work = Path(HERE) / "s"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config()
def attempt(name, fn):
    try: print(f"{name}: {fn()}", flush=True)
    except Exception as e: print(f"{name}: {type(e).__name__}: {str(e)[:120]} at {traceback.extract_tb(e.__traceback__)[-1].filename.split('/')[-1]}:{traceback.extract_tb(e.__traceback__)[-1].lineno}", flush=True)
def empty():                                                       # no scan at all before the first autosave
    MapServer(cfg).save("empty"); s = MapServer.load(cfg, "empty")
    for k, p in enumerate(packets[:40]): s.on_packet(p); s.background(1000 + k)
    return f"loaded, localised {s.joined}"
attempt("map without a scan", empty)
def resume_empty():
    a = MapServer(cfg); a.save("empty2"); g = a.guidance(0.0); s = MapServer.load(cfg, "empty2"); s.resume(g, 0.0)
    for k, p in enumerate(packets[:60]): s.on_packet(p); s.background(1000 + k)
    return f"resumed, localised {s.joined}, keyframes {len(s.backend.keyframes)}"
attempt("resume of a map without a scan", resume_empty)
def blind_view():                                                  # room map stored, robot now in the hall: nothing upright in sight
    m = feed(MapServer(cfg), packets); m.save("room"); s = MapServer.load(cfg, "room")
    for k, p in enumerate(hall): s.on_packet(p); s.background(1000 + k)
    return f"localised {s.joined}, searches {s.stored[0].searches}"
attempt("robot sees nothing upright", blind_view)
def few():                                                         # very few points per scan
    s = MapServer.load(cfg, "room")
    for k, p in enumerate(packets[:60]):
        q = ScanPacket.read(p.buffer()); q.points = p.points[:3]; q.moving = q.moving[:0]; s.on_packet(q); s.background(1000 + k)
    return f"localised {s.joined}, searches {s.stored[0].searches}"
attempt("three points per scan", few)
def none():
    s = MapServer.load(cfg, "room")
    for k, p in enumerate(packets[:60]):
        q = ScanPacket.read(p.buffer()); q.points = p.points[:0]; q.moving = q.moving[:0]; s.on_packet(q); s.background(1000 + k)
    return f"localised {s.joined}, searches {s.stored[0].searches}"
attempt("no static point per scan", none)
def low():                                                         # 0.35 m high kerbs and boxes only: something, but below the band
    m = MapServer(cfg)
    for k, p in enumerate(hall): m.on_packet(p)
    m.save("hallmap"); s = MapServer.load(cfg, "hallmap")
    for k, p in enumerate(packets[:10]): s.on_packet(p); s.background(1000 + k)
    return f"localised {s.joined}"
attempt("--map of the hall, robot in the room", low)
def sessions():                                                    # many short sessions
    m = MapServer(cfg)
    for n in range(6):
        for p in shifted(packets[20:60], 10.0 + n, make(None, [n * 0.0, 0, 0]), 100.0 * n): m.on_packet(p)
    return f"{len(m.stored)} maps aside, map_mb of the status {m.nbytes / 1e6:.1f}, really {sum(s.color.bytes + s.backend.bytes() + s.grid.nbytes for s in m.stored) / 1e6 + m.nbytes / 1e6:.1f}"
attempt("six odometry restarts in a row", sessions)
