import multiprocessing as mp, time, numpy as np
from realtime.runtime import contract as c
def writer(n):
    r = c.ring(c.SCAN, True, "t_"); time.sleep(0.6)
    rng = np.random.default_rng(0)
    for i in range(n):
        k = int(rng.integers(15000, 24000)); a = np.full((k, 3), i, np.float32)
        c.write_scan(r, a, np.full(k, i, np.float32), i, i + .1, time.monotonic()); time.sleep(0.004)
    time.sleep(0.5); r.close()
if __name__ == "__main__":
    p = mp.Process(target=writer, args=(400,)); p.start(); time.sleep(0.4)
    r = c.ring(c.SCAN, prefix="t_"); got = []; lat = []; bad = 0
    while r.wait(0.4):
        h, a = r.read(); lat.append(time.monotonic() - h[2]); bad += not (a == h[0]).all(); got.append(h[0])
        if len(got) == 100: time.sleep(0.12)   # a stall that overruns the ring
    print("got", len(got), "lost", r.lost, "torn", bad, "latency ms p50/p95", np.round(np.percentile(lat[:99], [50, 95]) * 1e3, 2), "ordered", got == sorted(got)); p.join()
