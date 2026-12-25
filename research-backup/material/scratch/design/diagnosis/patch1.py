"""Applies the prototype to my private copy w1 (never to the repository)."""
import re, sys
R = sys.argv[1] + "/realtime/cpp/"
def sub(path, a, b, count=1):
    s = open(path).read(); assert s.count(a) >= 1, (path, a[:60]); s = s.replace(a, b, count); open(path, "w").write(s)

H = R + "include/g1rt/planner.hpp"
sub(H, "  bool explain = false;           // fill LocalResult::table\n", """  // Prototype. people_model: 0 as before, 1 graded risk of the held command, 2 commit and react (two stages, graded).
  int people_model = 0;
  double commit_time = 0.48;      // until the robot knows better how somebody goes on, and until its legs have followed [s]
  double w_people = 25.0;         // of a sure and deep contact
  double w_react = 0.5;           // having to react at all
  double p_turn = 0.05;           // somebody turns round just now
  double p_turn_blocked = 0.25;   // ... whose way ends at a wall
  double gap_free = 0.30, gap_touch = 0.10, deep = 0.35;   // no cost above the first; steep below the second; full cost so deep inside [m]
  double gain_vy = 1.0, gain_back = 1.0;   // share of the command that the walk really does sideways and backwards
  double w_change = 0.0;          // against changing the mind, relative to the last command [per m/s]
  double w_haste = 8.0;           // to get away the robot may exceed the speed limit of the moment [per m/s]
  Eigen::Vector3d last = Eigen::Vector3d::Zero();   // command of the previous step
  bool explain = false;           // fill LocalResult::table
""")
B = R + "src/bind_planner.cpp"
sub(B, '      .def_readwrite("explain", &LocalPlannerConfig::explain);\n', "".join(f'      .def_readwrite("{k}", &LocalPlannerConfig::{k})\n' for k in
    "people_model commit_time w_people w_react p_turn p_turn_blocked gap_free gap_touch deep gain_vy gain_back w_change w_haste last".split()) + '      .def_readwrite("explain", &LocalPlannerConfig::explain);\n')

C = R + "src/planner.cpp"
# 1. speed limit: people may be a reason to be quicker
sub(C, "  const double vmax = std::min(c.max_vx, q.speed_limit);\n", """  const bool people = c.people_model > 0 && !q.moving.empty();
  const double vmax = people ? c.max_vx : std::min(c.max_vx, q.speed_limit);
""")
# 2. what the robot does with a command
sub(C, """          tw = std::clamp(wz - c.creep.z(), -c.max_wz, c.max_wz) + c.creep.z();
        }
""", """          tw = std::clamp(wz - c.creep.z(), -c.max_wz, c.max_wz) + c.creep.z();
        }
        if (c.people_model > 0) ty *= c.gain_vy, tx *= tx < 0 ? c.gain_back : 1.0;
""")
# 3. remember the poses of the rollout, no early end
sub(C, """          if (!q.moving.empty()) {
            float m;
""", """          if (people) {
            path[size_t(s)] = {float(x), float(y), float(std::cos(yaw)), float(std::sin(yaw))};
            if (s + 1 == commit) after = {x, y, yaw, cvx, cvy}, stuck = hit;
          }
          if (!q.moving.empty() && (!people || c.w_dynamic > 0)) {
            float m;
""")
sub(C, """        bool hit = false;
        std::fill(met.begin(), met.end(), 0);
""", """        bool hit = false, stuck = false;
        std::array<double, 5> after{};
        std::fill(met.begin(), met.end(), 0);
""")
sub(C, "  double best_score = 1e18;\n", """  const int commit = std::clamp(int(std::lround(c.commit_time / c.dt)), 1, all_steps);
  std::vector<std::array<float, 4>> path(size_t(all_steps), std::array<float, 4>{});
  People crowd(g, q, c);
  double best_score = 1e18;
""")
sub(C, """        const double score = c.w_goal * goal_cost""", """        double score = c.w_goal * goal_cost""")
sub(C, "c.w_dynamic_hit * risk + c.w_reference * ref", "(people ? 0.0 : c.w_dynamic_hit * risk) + c.w_reference * ref")
sub(C, """        if (c.explain)
          best.table.push_back(""", """        if (c.people_model > 0) score += c.w_change * (std::fabs(vx - c.last.x()) + std::fabs(vy - c.last.y()) + 0.3 * std::fabs(wz - c.last.z()));
        if (people) {
          score += c.w_haste * std::max(0.0, vx - q.speed_limit);
          if (score >= best_score && !c.explain) continue;          // the rest is never negative
          risk = crowd.cost(path, commit, after, stuck, static_clearance, unseen);
          score += risk;
        }
        if (c.explain)
          best.table.push_back(""")
# 4. the evaluation itself
sub(C, "LocalResult plan_local(const GridView& g, const LocalRequest& q, const LocalPlannerConfig& c) {\n", open(sys.argv[2]).read() + "\nLocalResult plan_local(const GridView& g, const LocalRequest& q, const LocalPlannerConfig& c) {\n")
