"""Stress test: somebody walks past in front of the robot and turns round when he is L behind it ("turn"), or somebody who stands sets off
towards the robot when it steps into his way ("setoff"), or he just walks on ("pass"). Planar bench, real navigator, planner and gate.
stress.py KIND RUNS FIRST [--set key:value,...] [--name N] [--out F]"""
import argparse, json, time
import numpy as np
from realtime.benchmarks import encounters as E
from replay import make


class Turner:
    radius = 0.22

    def __init__(self, rng, kind, x0, yr):
        self.kind, self.s, self.speed = kind, rng.choice([-1.0, 1.0]), float(rng.uniform(0.8, 1.3))
        self.L, self.x0, self.yr, self.off = float(rng.uniform(1.5, 3.2)), x0, yr, float(rng.uniform(0.1, 0.9))
        t_pass = rng.uniform(6.5, 9.5)
        self.turned = None
        if kind == "setoff":
            self.p, self.v = np.array([x0, yr + self.s * self.L]), np.zeros(2)
        else:
            self.p, self.v = np.array([x0, yr - self.s * self.speed * t_pass]), np.array([0.0, self.s * self.speed])
        self.rng = rng

    def advance(self, dt, now, robot):
        if self.turned is None:
            if self.kind == "turn" and self.s * (self.p[1] - robot[1]) > self.L: self.v, self.turned = -self.v, now
            elif self.kind == "setoff" and now > 6.3 and abs(robot[0] - self.x0) < self.off: self.v, self.turned = np.array([0.0, -self.s * self.speed]), now
        if abs(self.p[1]) > 4.6 and self.p[1] * self.v[1] > 0: self.v = np.zeros(2)      # gone
        self.p = self.p + dt * self.v

    def position(self): return self.p
    def velocity(self, now): return self.v


LAST = {}
def scenario(name, seed):
    kind = name.split("_")[1]; rng = np.random.default_rng([seed, 11, len(kind)]); x0, yr = 4.0, float(rng.uniform(-1.0, 1.0))
    start = (x0 - float(rng.uniform(0.7, 2.0)), yr, float(rng.uniform(-1.0, 1.0))); goal = (x0 + 3.5, yr + float(rng.uniform(-1.5, 1.5)))
    p = Turner(rng, kind, x0, yr); LAST["p"] = p
    return E.Hall((-2.0, -5.0, 12.0, 5.0), []), [p], start, goal


def one(kind, seed, config, trace=None):
    old, E.scenario = E.scenario, scenario
    try: r = E.run("stress_" + kind, seed, (lambda: config) if config is not None else None, max_time=30.0, trace=trace)
    finally: E.scenario = old
    p = LAST["p"]; r.update(L=round(p.L, 2), speed=round(p.speed, 2), turned=None if p.turned is None else round(p.turned, 2))
    return r


def table(rows):
    n = len(rows); hit = np.array([bool([c for c in r["contacts"] if c["allowed"]]) for r in rows]); L = np.array([r["L"] / r["speed"] for r in rows]); g = np.array([r["gap_m"] for r in rows])
    t = np.array([r["time_s"] for r in rows]); b = [(0, 1.6), (1.6, 2.0), (2.0, 2.5), (2.5, 4.5)]
    deep = g < -0.05
    return f"{hit.sum()}/{n} contact ({100*hit.mean():.0f} %), deeper than 5 cm {deep.sum()}; by time of warning L/v " + " ".join(f"{lo}-{hi} s: {hit[(L>=lo)&(L<hi)].sum()}/{((L>=lo)&(L<hi)).sum()}" for lo, hi in b) + f"; time p50 {np.median(t):.1f} p95 {np.percentile(t,95):.1f}; not arrived {sum(r['mode']!='arrived' for r in rows)}"


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("kind"); ap.add_argument("runs", type=int); ap.add_argument("first", type=int); ap.add_argument("--set", default=""); ap.add_argument("--name", default=""); ap.add_argument("--out"); ap.add_argument("--warning", default="0,9", help="only runs in which the time of warning L/v lies in this range")
    a = ap.parse_args(); rows = []; t0 = time.time()
    lo, hi = map(float, a.warning.split(",")); k = -1
    while len(rows) < a.runs:
        k += 1
        scenario("stress_" + a.kind, a.first + k)
        if not lo <= LAST["p"].L / LAST["p"].speed < hi: continue
        rows.append(one(a.kind, a.first + k, make(a.set)))
        if a.out:
            with open(a.out, "a") as f: f.write(json.dumps(rows[-1]) + "\n")
    print(f"{a.kind} {a.name or a.set or 'baseline'}: {table(rows)}   [{(time.time()-t0)/a.runs:.2f} s per run]")
