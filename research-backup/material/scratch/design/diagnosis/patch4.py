"""Adds 'he turns round now' as a 14th case to a private copy of the engineer's version, and keeps people in the list while they turn."""
D='/tmp/claude-0/s/952302915169/scratchpad/design/diagnosis/w4/realtime/'
def sub(path, pairs):
    s = open(D + path).read()
    for a, b in pairs:
        assert s.count(a) == 1, (path, s.count(a), a[:70]); s = s.replace(a, b)
    open(D + path, "w").write(s)
sub("cpp/src/planner.cpp", [
 ("  std::vector<Case> cases;\n  for (const MovingDisc& o : q.moving) {\n", """  constexpr size_t kCases = 14;
  std::vector<Case> cases;
  for (const MovingDisc& o : q.moving) {
    const double pace_ = o.v.norm();
    double turn = pace_ > 0.3 ? c.p_turn : 0.0;       // he turns round just now
    if (pace_ > 0.3 && c.p_turn_blocked > turn)       // ... which is likely when his way ends at something
      for (double d = 0.4; d < 1.6; d += 0.1) {
        int cx, cy;
        if (!g.index(o.p + o.v / pace_ * d, cx, cy)) break;
        if (g.state[size_t(cy) * size_t(g.w) + size_t(cx)] >= 2) { turn = c.p_turn_blocked; break; }
      }
    const float go = float(1.0 - turn);
"""),
 ("float(o.v.y()), float(o.r), 0.30f});", "float(o.v.y()), float(o.r), 0.30f * go});"),
 ("ring == 1 ? 0.0638f : 0.0529f});\n      }\n", "(ring == 1 ? 0.0638f : 0.0529f) * go});\n      }\n    cases.push_back({float(o.p.x()), float(o.p.y()), float(-o.v.x()), float(-o.v.y()), float(o.r), float(turn)});\n"),
 ("i % 13 == 0", "i % kCases == 0"), ("cases[13 * p]", "cases[kCases * p]"), ("o.i / 13", "o.i / kCases")])
sub("cpp/include/g1rt/planner.hpp", [("  double w_haste = 8.0;", "  double p_turn = 0.0, p_turn_blocked = 0.0;     // probability that somebody turns round just now, in the open and in front of something\n  double w_haste = 8.0;")])
sub("cpp/src/bind_planner.cpp", [('      .def_readwrite("w_haste", &LocalPlannerConfig::w_haste)', '      .def_readwrite("w_haste", &LocalPlannerConfig::w_haste)\n      .def_readwrite("p_turn", &LocalPlannerConfig::p_turn)\n      .def_readwrite("p_turn_blocked", &LocalPlannerConfig::p_turn_blocked)')])
sub("navigation/navigator.py", [
 ("        tracks = [t for t in local.tracks if t.hits >= 2 and np.linalg.norm(t.velocity) > local.config.moving_speed * 0.7]\n", """        fast = lambda t: np.linalg.norm(t.velocity) > local.config.moving_speed * 0.7
        for t in local.tracks:
            if t.hits >= 2 and fast(t): self._walked[getattr(t, "id", id(t))] = now
        tracks = [t for t in local.tracks if t.hits >= 2 and (fast(t) or (c.keep_people > 0 and now - self._walked.get(getattr(t, "id", id(t)), -1e9) < c.keep_people))]
"""),
 ("        self._stepped = 0.0                  # time of the last step\n", "        self._stepped = 0.0                  # time of the last step\n        self._walked = {}\n"),
 ("class NavigatorConfig:\n", "class NavigatorConfig:\n    keep_people: float = 0.0\n")])
