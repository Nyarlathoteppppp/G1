"""Writes variants of the navigator for experiments: nav_v0.py (as committed), nav_v1.py (watch on the last turn), nav_v2.py (and turn where there is room)."""
src = open("/home/user/wt/find/realtime/navigation/navigator.py").read().replace("from .reanchor", "from realtime.navigation.reanchor")
D = "/tmp/claude-0/s/952302915169/scratchpad/wt_find/"
open(D + "nav_v0.py", "w").write(src)
old = """                out.note = "final turn"
                return self._supervise(now, out, plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), pose[2], near)
"""
assert src.count(old) == 1
v1 = src.replace(old, """                out.note = "final turn"
                moves, turn = plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), abs(float(wrap(goal_yaw - yaw)))
                if turn < self._best_turn - c.goal_yaw_tolerance:
                    self._best_turn, self._best_t = turn, now
                if now - self._best_t > c.progress_time:
                    out.note, moves = "no progress in the final turn", False
                    self._blocked_since = -np.inf
                return self._supervise(now, out, moves, pose[2], near)
""").replace("        self._best, self._best_t = np.inf, -np.inf ", "        self._best_turn = np.inf\n        self._best, self._best_t = np.inf, -np.inf ").replace(
    "self._recovery, self._blocked_since, self._best = None, None, np.inf\n", "self._recovery, self._blocked_since, self._best, self._best_turn = None, None, np.inf, np.inf\n")
assert v1.count("_best_turn") == 4, v1.count("_best_turn")
open(D + "nav_v1.py", "w").write(v1)
old = """            if goal_distance < c.goal_radius:
                if self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance:
                    self.mode = out.mode = Mode.ARRIVED
                    return out
"""
assert v1.count(old) == 1
v2 = v1.replace(old, """            if goal_distance < c.goal_radius and (self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance):
                self.mode = out.mode = Mode.ARRIVED
                return out
            gx, gy = np.floor((gp - origin) / cell).astype(int)
            there = float(esdf[gy, gx]) if 0 <= gy < state.shape[0] and 0 <= gx < state.shape[1] else 0.0
            if goal_distance < c.goal_radius and (near >= self._reach or there < near + 0.05):
""").replace("        self.drift = DriftObserver(lag=c.local.lag_v)\n", "        self.drift = DriftObserver(lag=c.local.lag_v)\n        self._reach = max(np.hypot(d.x, d.y) + d.r for d in c.local.footprint) + c.local.margin\n")
open(D + "nav_v2.py", "w").write(v2)

# v3: the last turn begins in the inner half of the goal circle (or where the robot cannot get closer) and ends when the robot has left the circle
old = """            if goal_distance < c.goal_radius:
                if self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance:
                    self.mode = out.mode = Mode.ARRIVED
                    return out
                out.note = "final turn"
                return self._supervise(now, out, plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), pose[2], near)
"""
assert src.count(old) == 1
def rule(s, inner):
    s = s.replace(old, f"""            if goal_distance < c.goal_radius and (self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance):
                self.mode = out.mode = Mode.ARRIVED
                return out
            self._turning = goal_distance < c.goal_radius and (self._turning or goal_distance < {inner} * c.goal_radius)
            if self._turning:
                out.note = "final turn"
                return self._supervise(now, out, plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), pose[2], near)
""")
    a = "        moves = plan(c.local, field_, out.prior.path, limit)         # the heading of the goal has to wait until the robot is there\n"
    assert s.count(a) == 1
    s = s.replace(a, a + "        self._turning = not moves and goal_distance < c.goal_radius\n")
    a = "        self._best, self._best_t = np.inf, -np.inf "
    assert s.count(a) == 1
    return s.replace(a, "        self._turning = False\n" + a)
open(D + "nav_v3.py", "w").write(rule(src, 0.5))
open(D + "nav_v3b.py", "w").write(rule(src, 0.7))

# v4: like v3, but the turn also begins as soon as the way to the goal has no step any more; v5: hysteresis outside (turn until 1.5 radii)
def rule4(s, inner, outer=1.0):
    s = s.replace(old, f"""            if goal_distance < c.goal_radius and (self.goal.yaw is None or abs(wrap(goal_yaw - yaw)) < c.goal_yaw_tolerance):
                self.mode = out.mode = Mode.ARRIVED
                return out
            self._turning = goal_distance < c.goal_radius * ({outer} if self._turning else {inner}) 
            if self._turning:
                out.note = "final turn"
                return self._supervise(now, out, plan(self._turn, limit=0.0, distance=0.0, heading=goal_yaw), pose[2], near)
""")
    a = "        self._best, self._best_t = np.inf, -np.inf "
    return s.replace(a, "        self._turning = False\n" + a)
open(D + "nav_v5.py", "w").write(rule4(src, 1.0, 1.5))
v4 = rule(src, 0.5).replace("        self._turning = not moves and goal_distance < c.goal_radius\n", "        self._turning = goal_distance < c.goal_radius and not (moves and np.hypot(*(out.command[:2] + self.drift.bias[:2])) > 0.05)\n")
assert v4.count("> 0.05)") == 1
open(D + "nav_v4.py", "w").write(v4)
