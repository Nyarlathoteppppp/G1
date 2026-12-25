// Grid search and velocity-space local planning for a walking robot.
#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {

using V2 = Eigen::Vector2d;

struct GridView {        // row-major [y][x]
  int w = 0, h = 0;
  double cell = 0.08;
  V2 origin = V2::Zero();        // lower corner of cell (0, 0)
  const uint8_t* state = nullptr;  // CellState
  const float* esdf = nullptr;     // clearance to obstacles [m]

  bool index(const V2& p, int& x, int& y) const {
    x = ifloor((p.x() - origin.x()) / cell);
    y = ifloor((p.y() - origin.y()) / cell);
    return x >= 0 && y >= 0 && x < w && y < h;
  }
  V2 center(int i) const { return {origin.x() + (i % w + 0.5) * cell, origin.y() + (i / w + 0.5) * cell}; }
};

struct GridPlannerConfig {
  double inscribed = 0.26;        // less clearance than this is a collision [m]
  double comfortable = 0.75;      // more clearance than this is free of extra cost [m]
  double clearance_weight = 5.0;
  double unknown_cost = 2.5;      // cost factor of cells nobody has seen yet
  bool allow_unknown = true;
  double escape_radius = 0.6;     // around the start, tight cells are passable at high cost [m]
};

struct PathResult {
  bool ok = false;
  bool goal_blocked = false;      // the goal itself is not standable, `goal_used` is the closest point that is
  double cost = 0;                // [m], weighted
  double length = 0;              // [m]
  V2 goal_used = V2::Zero();
  std::vector<V2> path;           // start to goal
  int expanded = 0;
  double ms = 0;
};

struct Frontier {
  V2 point = V2::Zero();          // reachable cell of the cluster closest to its centre
  V2 centroid = V2::Zero();
  double cost = 0;                // travel cost from the start [m]
  int cells = 0;
};

// A* with clearance-dependent costs. If the goal cannot be reached, the reachable cell nearest to it
// (within goal_tolerance) is used.
PathResult plan_path(const GridView& g, const V2& start, const V2& goal, const GridPlannerConfig& c, double goal_tolerance);
// Cost-to-go from every cell to the closest source (Dijkstra). Unreachable cells are +inf.
void cost_to_go(const GridView& g, const std::vector<std::pair<V2, float>>& sources, const GridPlannerConfig& c, std::vector<float>& out);
// Boundaries between known free and unknown space that are reachable from the start.
std::vector<Frontier> find_frontiers(const GridView& g, const V2& start, const GridPlannerConfig& c, int min_cells);

struct Disc {
  double x, y, r;                 // body frame
};
struct MovingDisc {
  V2 p, v;
  double r = 0.3;
  double sigma_v = 0.2;           // uncertainty of the velocity [m/s]
  V2 gait = v;                    // the velocity before he slowed down, if he has: he may be turning round
};

struct LocalPlannerConfig {
  // Horizontal envelope of the walking G1 with the forearms pointing forward, taken from the official model:
  // hands up to 0.37 m ahead, 0.20 m to the side, feet 0.23 m behind the pelvis. Measure it again on the robot.
  std::vector<Disc> footprint = {{0.23, 0.08, 0.165}, {0.23, -0.08, 0.165}, {0.02, 0.06, 0.19}, {0.02, -0.06, 0.19}, {-0.10, 0.0, 0.21}};
  double margin = 0.03;           // clearance needed at min_speed and when turning on the spot: map error, sway [m]
  double margin_speed = 0.25;     // and additionally per m/s above it, so that narrow places are passed slowly
  double own_radius = 0.45;       // unknown cells this close to the start are the robot's own shadow [m]
  double comfortable = 0.45;      // desired clearance beyond the footprint [m]

  double max_vx = 0.6, min_vx = -0.3, max_vy = 0.3, max_wz = 0.6;
  double min_speed = 0.12;        // slower commands are not offered: a walking controller may ignore them [m/s]
  double acc_x = 0.8, acc_y = 0.5, acc_w = 1.5;
  double lag_v = 0.35, lag_w = 0.15;  // first-order response of the walking controller [s]
  // The safety gate and the adapter let a command grow only this fast [m/s^2, rad/s^2]; it may get smaller at once.
  double release_v = 0.8, release_w = 2.0;
  // What the legs make of a command to the side or backwards. Measured with the walking controller in simulation (0.77 and 0.90);
  // measure it again on the robot. Too large a value makes the planner count on a way out that does not exist.
  double gain_side = 0.77, gain_back = 0.90;
  // What the robot does on top of its command, for example creeping sideways [m/s, m/s, rad/s]. The caller subtracts it from
  // the command, which works only up to the largest command that is let through; the rollouts know that.
  Eigen::Vector3d creep = Eigen::Vector3d::Zero();
  double decel = 0.8, stop_reaction = 0.30;   // every command must leave room to stop: v (age + reaction) + v^2 / (2 decel)

  double horizon = 2.4, dt = 0.12;
  // Being able to stop is not enough when something moves towards the robot: it would stand in the way.
  // Rollouts are therefore checked against moving objects for longer, including the time after a stop.
  double dynamic_horizon = 4.2;
  double person_sigma_v = 0.15;   // people do not keep their velocity exactly [m/s]
  double person_gap = 0.10;       // closer than this counts as contact: arms, sway [m]
  // A command is only certain to be followed for this long: until the robot has noticed how somebody really goes on, and
  // its legs have followed [s]. What counts most is whether it can still get away then, see `trapped` in plan_local.
  double commit_time = 1.08;
  int samples_vx = 8, samples_vy = 5, samples_wz = 15;

  double w_goal = 1.0, w_heading = 0.5, w_clearance = 0.8, w_smooth = 0.15, w_lateral = 1.2, w_backward = 1.0;
  double w_reference = 0.6, w_dynamic = 1.2, w_dynamic_hit = 8.0;
  double w_trapped = 40.0;        // contact that no reaction can avoid any more
  double w_haste = 8.0;           // to get away from somebody the robot may exceed the speed limit of the moment [per m/s]
  double p_turn = 0.05;           // probability that somebody begins to turn round just now,
  double p_slowing = 0.3;         // ... that somebody is turning round who has lost more than half of his speed,
  double turn_time = 1.0;         // ... and that takes so long [s]; people at ease need twice the time
  // With people around: walking differently from what was decided last [per m/s]. The legs need about a second to follow, so a robot that
  // wavers does neither. Fades in the time `change_time` after the last change, or the robot might stand there for ever.
  double w_change = 3.0, change_time = 1.5;
  bool explain = false;           // fill LocalResult::table
};

struct LocalRequest {
  V3 pose = V3::Zero();           // x y yaw at the time the command takes effect
  V3 velocity = V3::Zero();       // vx vy wz, body frame
  std::optional<V3> released;     // the command that the safety gate has let through last; as fast as the robot walks if unknown
  std::optional<V3> decided;      // what this planner chose last,
  double decided_for = 0;         // and for how long that has been about the same [s]
  double speed_limit = 1e9;       // slower than max_vx, e.g. close to the goal
  double age = 0;                 // of the newest obstacle information when the command takes effect [s]
  const float* cost_to_go = nullptr;    // same grid
  std::vector<MovingDisc> moving;
  std::vector<V2> reference;      // optional path prior, e.g. from a learned planner
  double goal_yaw = std::numeric_limits<double>::quiet_NaN();  // only used close to the goal
  double goal_distance = 1e9;
};

struct LocalResult {
  bool feasible = false;
  V3 command = V3::Zero();
  double score = 0, clearance = 0, time_to_collision = 0;
  double time_to_contact = 0;     // with a moving object, inf when none is predicted
  int candidates = 0, admissible = 0;
  std::vector<V3> trajectory;     // predicted poses of the selected command
  // For every admissible command: vx vy wz, score, and the unweighted goal, heading, clearance, miss, smallest clearance,
  // risk of contact with somebody, closeness to somebody, share of the cases in which the robot is trapped (-1: not worked out).
  std::vector<std::array<float, 12>> table;
  double ms = 0;
};

LocalResult plan_local(const GridView& g, const LocalRequest& q, const LocalPlannerConfig& c);

}  // namespace g1rt
