import multiprocessing as mp, time, numpy as np
from realtime.runtime.channels import SharedLatest
def w():
    s = SharedLatest("t_slot", 6_300_000, True); t0 = time.monotonic(); i = 0
    while time.monotonic() - t0 < 4: i += 1; s.write(np.full((1080, 1920, 3), i % 251, np.uint8), i=i); time.sleep(0.012)
    s.close()
if __name__ == "__main__":
    p = mp.Process(target=w); p.start(); time.sleep(0.5); s = SharedLatest("t_slot", 6_300_000); lat = []; bad = 0; t0 = time.monotonic()
    while time.monotonic() - t0 < 3:
        r = s.read()
        if r is None: time.sleep(0.0005); continue
        h, a = r; lat.append(time.monotonic() - h["wall"]); bad += not (a == h["i"] % 251).all()
    print("reads", len(lat), "torn", bad, "skipped", s.skipped, "ms", np.round(np.percentile(lat, [50, 95]) * 1e3, 2)); p.join()
