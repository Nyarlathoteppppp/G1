"""Finding 7 with the lines of app.mapping: the run ends (`--save live`) while the autosave thread writes the same directory."""
import sys, os, shutil, time, threading
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from common import *
from pathlib import Path
threading.excepthook = lambda a: errors.append(f"autosave thread {a.exc_type.__name__}")
packets, truth = room_run(); work = Path(HERE) / "x7"; shutil.rmtree(work, ignore_errors=True); work.mkdir(); os.chdir(work)
cfg = g1.core_config(); m = MapServer(cfg)
for p in packets: m.on_packet(p)
rng = np.random.default_rng(int(sys.argv[1])); bad = exits = both = 0; N = 120
t = time.perf_counter(); m.save("live"); one = time.perf_counter() - t
for i in range(N):
    errors = []
    saving = threading.Thread(target=m.storage("live"), daemon=True); saving.start()
    time.sleep(rng.uniform(0, one))
    code = 0
    try:
        try: m.save("live")
        except ValueError: pass                       # app.mapping expects nothing else
        finally: saving.join(20.0)                    # Mapping.close
    except OSError as e: code = 1
    try: MapServer.load(cfg, "live"); ok = True
    except Exception as e: ok = False; kind = type(e).__name__
    exits += code; bad += not ok; both += bool(errors)
print(f"one save takes {one:.2f} s. {N} ends during an autosave of the same directory: program ends with an error {exits} times, the autosave thread {both} times, directory unreadable afterwards {bad} times" + (f" (last: {kind})" if bad else ""))
