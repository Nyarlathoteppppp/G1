"""J: the final `--save` (or a `save` request) while the autosave thread still writes the same directory."""
import sys, os, threading, shutil, traceback
from pathlib import Path
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
packets, truth = room_run()
work = Path(HERE) / "j"; shutil.rmtree(work, ignore_errors=True); work.mkdir()
cfg = g1.core_config()
m = MapServer(cfg)
for p in packets[:-20]: m.on_packet(p)
c = m.color.extract()
for k in range(1, 6): m.color.load(c["xyz"] + np.float32([0, 7.3 * k, 0]), c["rgb"], c["info"], c["hits"], c["views"], c["owner"])
for wait in (0.0, 0.05, 0.3, 0.8, 1.5):
    out = work / f"map_{wait}"
    m.save(out)
    errors = []
    def job(w=m.storage(out)):
        try: w()
        except Exception as e: errors.append(f"autosave thread: {type(e).__name__}: {str(e)[-90:]}")
    th = threading.Thread(target=job, daemon=True); th.start()
    time.sleep(wait)
    for p in packets[-20:-12]: m.on_packet(p)
    try: m.save(out)
    except Exception as e: errors.append(f"save: {type(e).__name__}: {str(e)[-90:]}")
    th.join()
    try: MapServer.load(cfg, out); r = "loads"
    except Exception as e: r = f"load: {type(e).__name__}: {str(e)[-60:]}"
    print(f"save starts {wait:4.2f} s after the autosave:", errors, "|", r, flush=True)
