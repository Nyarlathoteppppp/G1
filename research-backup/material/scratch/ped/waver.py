"""waver.py SPEC...: somebody walks towards the robot, almost exactly in the middle; how often does the robot change its mind about the side?"""
import sys, multiprocessing as mp, numpy as np, importlib.util
import realtime.tests.test_people as T
from realtime.benchmarks.encounters import DT, SENT, Body
from realtime.runtime.messages import Goal, Guidance
from realtime.safety.supervisor import SafetyConfig
from realtime.tests.test_safety_and_planner import Room
spec = importlib.util.spec_from_file_location("variants", "/tmp/claude-0/s/952302915169/scratchpad/ped/variants.py"); V = importlib.util.module_from_spec(spec); sys.modules["variants"] = V; spec.loader.exec_module(V)
def one(job):
    s, seed, speed, y0, width = job
    rng = np.random.default_rng(seed)
    nav = T.LocalNavigator(V.make("" if s == "-" else s)()); body, acc, goal = Body((0.0, 0.0, 0.0), rng), SafetyConfig().acc_v * DT, Goal(1, np.array([6.0, 0.0]))
    view, discs = Room(9.0).view(), np.array([(d.x, d.y, d.r) for d in nav.cfg.local.footprint])
    sent, waiting, low, said = np.zeros(3), [], np.inf, []
    for n in range(int(6.5 / speed / DT)):
        t = n * DT; at = lambda t: 5.5 - speed * t
        if n % 5 == 0:
            e, f = rng.normal(0, 0.025, 2), rng.normal(0, 0.05, 2)
            view.tracks[:] = [T.track((at(t - 0.05) + e[0], y0 + e[1]), (-speed + f[0], f[1]), t - 0.05)]
            q = body.ahead(t, 0.08)
            nav.accept(Guidance(t, np.eye(4), goal, np.array([body.q[:2], goal.position])))
            cmd = nav.step(t, view, T.make(T.rot("z", q[2]), [*q[:2], 0.0]), body.velocity(t), 0.13, None, sent).command
            waiting.append((t + SENT, cmd)); said.append(cmd)
        aim = waiting.pop(0)[1] if waiting and waiting[0][0] <= t else aim if n else sent
        sent = np.where(np.abs(aim) > np.abs(sent), sent + np.clip(aim - sent, -acc, acc), aim)
        body.step(t, sent)
        hull = body.q[:2] + discs[:, :2] @ T.rot("z", body.q[2])[:2, :2].T
        low = min(low, float((np.hypot(hull[:, 0] - at(t + DT), hull[:, 1] - y0) - discs[:, 2]).min()) - 0.22)
    vy = np.array(said)[:, 1]; side = np.sign(vy[np.abs(vy) > 0.12]); jump = np.linalg.norm(np.diff(np.array(said)[:, :2], axis=0), axis=1)
    return s, int((np.diff(side) != 0).sum()), float((jump > 0.25).mean() * 10), low
if __name__ == "__main__":
    specs = sys.argv[1:]
    jobs = [(s, k, v, y, 0) for s in specs for k in range(6) for v in (0.8, 1.2) for y in (-0.05, 0.0, 0.05)]
    with mp.get_context("spawn").Pool(4) as pool: rows = pool.map(one, jobs, chunksize=6)
    for s in specs:
        r = np.array([x[1:] for x in rows if x[0] == s]); print(f"{s:40s} changes of the side {r[:,0].mean():.2f} (max {r[:,0].max():.0f}), jumps/s {r[:,1].mean():.2f}, contacts {(r[:,2]<0).sum()}/{len(r)}, gap p10 {np.percentile(r[:,2],10):.2f} p50 {np.median(r[:,2]):.2f}")
