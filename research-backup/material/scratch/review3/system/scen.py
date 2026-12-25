"""scen.py NAME_PREFIX... : scenarios of the review"""
import sys, time; sys.path.insert(0, "/tmp/claude-0/s/952302915169/scratchpad/review3/system")
from mid import *
S = {}
def hall(*men, box=(-2, -5, 12, 5), walls=(), pillars=()):
    w = room(*box, *walls, pillars=pillars); w.walkers = list(men); return w
DOOR = ((3.5, -4, 3.5, -0.475), (3.5, 0.475, 3.5, 4))
def door(*men): return hall(*men, box=(-3, -4, 10, 4), walls=DOOR)

# --- same direction, beside the robot (robot walks 0.5 m/s from t = 2)
for v in (0.4, 0.5, 0.6, 0.8):
    for side in (0.75, 1.1):
        S[f"beside_v{v}_y{side}"] = lambda v=v, side=side: (hall(route([(0.0, side), (11.5, side)], v, 2.0)), dict(goal=(10, 0)))
for v in (0.4, 0.6):
    S[f"corridor_beside_v{v}"] = lambda v=v: (hall(route([(0.0, 0.55), (15, 0.55)], v, 2.0), box=(-2, -1.1, 16, 1.1)), dict(goal=(12, -0.4), start=(0, -0.45, 0)))
S["corridor_ahead_slow0.35"] = lambda: (hall(route([(1.6, 0.0), (15, 0.0)], 0.35, 2.0), box=(-2, -1.0, 16, 1.0)), dict(goal=(10, 0.0)))
S["hall_ahead_slow0.4"] = lambda: (hall(route([(1.6, 0.0), (11.5, 0.0)], 0.4, 2.0)), dict(goal=(10, 0.0)))
# --- through the door towards the robot; `late`: when he is in the doorway
for late in (4.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 13.0):
    S[f"door_meet_{late}"] = lambda late=late: (door(route([(9.0, 0.0), (-2.6, 0.0)], 1.0, late - 5.5)), dict(goal=(7, 0)))
for late in (7.0, 8.0, 9.0, 10.0):
    S[f"door_meet_turnaside_{late}"] = lambda late=late: (door(route([(9.0, 0.5), (3.5, 0.0), (2.4, 0.0), (0.0, 3.4)], 1.0, late - 5.5)), dict(goal=(7, 0)))
# --- stands in the doorway, then walks off
for s in (10, 20, 30, 45, 60):
    S[f"door_stands_{s}"] = lambda s=s: (door(route([(6.0, 2.0), (3.5, 0.0), (1.5, 2.8), (-2.6, 2.8)], 1.0, 0.0, stops=[(3.20, s)])), dict(goal=(7, 0), max_time=130))
# --- three abreast
for gapm in (0.6, 0.8):
    for off in (0.0, 0.6, 1.2):
        for v in (1.0,):
            S[f"abreast_d{gapm}_y{off}_v{v}"] = lambda gapm=gapm, off=off, v=v: (hall(*[route([(11.5, off + k * gapm), (-1.6, off + k * gapm)], v, 3.0) for k in (-1, 0, 1)]), dict(goal=(10, 0)))
# --- circles
for r in (1.2, 1.6, 2.2):
    for v in (0.7, 1.1):
        def ring(m, dt, now, robot, r=r, v=v):
            a = m.mem.get("a", np.pi / 2)
            a += v / r * dt * (now > 1.0); m.mem["a"] = a
            c = m.mem.get("c", robot); c = c + np.clip(robot - c, -0.8 * dt, 0.8 * dt); m.mem["c"] = c      # his circle follows the robot
            m.p = c + r * np.array([np.cos(a), np.sin(a)])
        S[f"circles_r{r}_v{v}"] = lambda r=r, v=v, ring=ring: (hall(Man((0.0, r), ring)), dict(goal=(10, 0)))
        S[f"ring_fixed_r{r}_v{v}"] = lambda r=r, v=v: (hall(route([(4 + r * np.cos(a), r * np.sin(a)) for a in np.linspace(0, 2 * np.pi, 40, endpoint=False)], v, 0.0, loop=True)), dict(goal=(10, 0)))
# --- stops right in front of the robot and stands for a minute
for box, n in (((-2, -5, 12, 5), "hall"), ((-2, -1.2, 14, 1.2), "corr2.4"), ((-2, -0.95, 14, 0.95), "corr1.9")):
    for d in (0.8, 1.3):
        def stopper(m, dt, now, robot, d=d):
            if m.mem.get("until") is None:
                if np.linalg.norm(robot - m.p) < d + 0.4 + 0.22: m.mem["until"] = now + 60
                else: m.p = m.p + [-1.0 * dt * (now > 3.0), 0]
            elif now > m.mem["until"]: m.p = m.p + [-1.0 * dt, 0]
        S[f"stops_{n}_{d}"] = lambda box=box, stopper=stopper: (hall(Man((9.0, 0.05), stopper), box=box), dict(goal=(10, 0), max_time=110))
# --- goal on a line where people walk
S["goal_on_line_1"] = lambda: (hall(route([(8.0, -4.3), (8.0, 4.3)], 1.0, 0.0, loop=True)), dict(goal=(8, 0), max_time=90))
S["goal_on_line_2"] = lambda: (hall(route([(8.0, -4.3), (8.0, 4.3)], 1.0, 0.0, loop=True), route([(8.0, 4.3), (8.0, -4.3)], 1.2, 4.0, loop=True)), dict(goal=(8, 0), max_time=90))
S["goal_on_line_3"] = lambda: (hall(*[route([(8.0, -4.3), (8.0, 4.3)], 1.0, 5.7 * k, loop=True) for k in range(3)]), dict(goal=(8, 0), max_time=90))
# --- last turn on the spot
for late in (0.0, 1.0, 2.0, 3.0):
    def through(m, dt, now, robot, late=late):
        if "go" not in m.mem and np.linalg.norm(robot - [6.0, 0]) < 0.35: m.mem["go"] = now + late
        if now >= m.mem.get("go", 1e9): m.p = m.p + [0, 1.0 * dt]
    S[f"last_turn_{late}"] = lambda late=late, through=through: (hall(Man((6.0, -3.5), through)), dict(goal=(6, 0), goal_yaw=np.pi, max_time=60))
S["last_turn_alone"] = lambda: (hall(), dict(goal=(6, 0), goal_yaw=np.pi, max_time=60))
# --- fast
for off in (0.0, 0.3):
    S[f"fast_headon_y{off}"] = lambda off=off: (hall(route([(15.5, off), (-3.6, off)], 1.6, 3.0), box=(-4, -5, 16, 5)), dict(goal=(12, 0)))
    S[f"fast_behind_y{off}"] = lambda off=off: (hall(route([(-11.5, off), (19.0, off)], 1.6, 2.0), box=(-12, -5, 20, 5)), dict(goal=(14, 0)))
for x in (2.5, 3.5, 4.5):
    S[f"fast_cross_x{x}"] = lambda x=x: (hall(route([(x, -7.5), (x, 7.5)], 1.6, 2.4), box=(-2, -8, 12, 8)), dict(goal=(10, 0)))
# --- between pillars
PIL = tuple((x, -1.0, 0.25) for x in np.arange(0.5, 9.6, 1.1))
for x, late in ((3.25, 3.2), (3.25, 3.8), (3.25, 4.4), (5.45, 7.4), (5.45, 8.0), (5.45, 8.6)):
    S[f"pillars_x{x}_{late}"] = lambda x=x, late=late: (hall(route([(x, -4.4), (x, 4.4)], 1.1, late), pillars=PIL), dict(goal=(10, 0)))
if __name__ == "__main__":
    import re
    t0 = time.time()
    for k in S:
        if any(re.match(p, k) for p in sys.argv[1:]):
            w, a = S[k](); r = run(w, **a); show(k, r)
            if time.time() - t0 > 205: print("STOP after", k); break
    print(round(time.time() - t0), "s")
