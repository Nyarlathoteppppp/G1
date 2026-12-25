#include "planner2.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>

#include "g1rt/local_map.hpp"

namespace g1rt {
namespace {
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1}, DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};
constexpr float DL[8] = {1, 1, 1, 1, 1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

// Traversal cost per metre, or +inf. Always >= 1 so that the octile distance stays admissible.
class CostField {
 public:
  CostField(const GridView& g, const GridPlannerConfig& c, const V2* start) : g_(g), c_(c) {
    has_start_ = start && g.index(*start, sx_, sy_);
    esc2_ = float(c.escape_radius * c.escape_radius / (g.cell * g.cell));
    scale_ = float(1.0 / std::max(1e-6, c.comfortable - c.inscribed));
  }
  float operator()(int i) const {
    const uint8_t s = g_.state[i];
    if (s == kObstacle || s == kDrop) return kInf;
    if (s == kUnknown && !c_.allow_unknown) return kInf;
    const float d = g_.esdf[i];
    float k = 1.f;
    if (d < float(c_.inscribed)) {
      // A robot that already stands close to something must be able to walk away from it.
      if (!has_start_) return kInf;
      const float dx = float(i % g_.w - sx_), dy = float(i / g_.w - sy_);
      if (dx * dx + dy * dy > esc2_) return kInf;
      k += float(c_.clearance_weight) * 4.f;
    } else if (d < float(c_.comfortable)) {
      const float q = (float(c_.comfortable) - d) * scale_;
      k += float(c_.clearance_weight) * q * q;
    }
    return s == kUnknown ? k * float(c_.unknown_cost) : k;
  }

 private:
  const GridView& g_;
  const GridPlannerConfig& c_;
  int sx_ = 0, sy_ = 0;
  bool has_start_ = false;
  float esc2_ = 0, scale_ = 1;
};

struct Item {
  float f;
  int i;
  bool operator<(const Item& o) const { return f > o.f; }
};
}  // namespace

PathResult plan_path(const GridView& g, const V2& start, const V2& goal, const GridPlannerConfig& c, double tolerance) {
  PathResult r;
  const auto t0 = Clock::now();
  int sx, sy, gx, gy;
  if (!g.index(start, sx, sy)) return r;
  const CostField field(g, c, &start);
  const bool inside = g.index(goal, gx, gy);
  if (!inside) {  // aim for the border cell on the way to the goal
    gx = std::clamp(ifloor((goal.x() - g.origin.x()) / g.cell), 0, g.w - 1);
    gy = std::clamp(ifloor((goal.y() - g.origin.y()) / g.cell), 0, g.h - 1);
  }
  const int n = g.w * g.h, s = sy * g.w + sx, e = gy * g.w + gx;
  static thread_local std::vector<float> cost;
  static thread_local std::vector<int> from;
  cost.assign(size_t(n), kInf);
  from.assign(size_t(n), -1);
  auto h = [&](int i) {
    const float dx = std::fabs(float(i % g.w - gx)), dy = std::fabs(float(i / g.w - gy));
    return std::max(dx, dy) + 0.41421356f * std::min(dx, dy);
  };
  std::priority_queue<Item> open;
  cost[size_t(s)] = 0;
  open.push({h(s), s});
  int best = -1;
  float best_h = kInf;
  while (!open.empty()) {
    const Item it = open.top();
    open.pop();
    const int i = it.i;
    const float gi = cost[size_t(i)];
    if (it.f > gi + h(i) + 1e-3f) continue;
    ++r.expanded;
    const float hi = h(i);
    if (hi < best_h) best_h = hi, best = i;
    if (i == e) break;
    const float ci = i == s ? std::min(field(i), 1.f + float(c.clearance_weight) * 4.f) : field(i);
    const int x = i % g.w, y = i / g.w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX[k], ny = y + DY[k];
      if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
      const int j = ny * g.w + nx;
      const float cj = field(j);
      if (cj == kInf) continue;
      if (k >= 4 && (field(y * g.w + nx) == kInf || field(ny * g.w + x) == kInf)) continue;  // no corner cutting
      const float q = gi + DL[k] * 0.5f * (ci + cj);
      if (q < cost[size_t(j)] - 1e-4f) {
        cost[size_t(j)] = q;
        from[size_t(j)] = i;
        open.push({q + h(j), j});
      }
    }
  }
  const bool exact = cost[size_t(e)] < kInf;
  const int end = exact ? e : best;
  r.goal_blocked = !exact;
  if (end >= 0 && (exact || double(best_h) * g.cell <= tolerance)) {
    r.ok = true;
    r.cost = double(cost[size_t(end)]) * g.cell;
    for (int i = end; i >= 0; i = from[size_t(i)]) r.path.push_back(g.center(i));
    std::reverse(r.path.begin(), r.path.end());
    r.path.front() = start;
    if (exact && inside) r.path.back() = goal;
    r.goal_used = r.path.back();
    for (size_t k = 1; k < r.path.size(); ++k) r.length += (r.path[k] - r.path[k - 1]).norm();
  }
  r.ms = ms_since(t0);
  return r;
}

void cost_to_go(const GridView& g, const std::vector<std::pair<V2, float>>& sources, const GridPlannerConfig& c,
                std::vector<float>& out) {
  const int n = g.w * g.h;
  out.assign(size_t(n), kInf);
  std::priority_queue<Item> open;
  static thread_local std::vector<float> field;
  field.resize(size_t(n));
  const CostField f(g, c, nullptr);
  for (int i = 0; i < n; ++i) field[size_t(i)] = f(i);
  for (const auto& s : sources) {
    int x, y;
    if (!g.index(s.first, x, y)) continue;
    const int i = y * g.w + x;
    const float v = s.second / float(g.cell);
    if (v < out[size_t(i)]) {
      out[size_t(i)] = v;
      open.push({v, i});
    }
  }
  while (!open.empty()) {
    const Item it = open.top();
    open.pop();
    const int i = it.i;
    if (it.f > out[size_t(i)]) continue;
    // Sources may lie in tight cells; leave them at a finite cost.
    const float ci = std::min(field[size_t(i)], 1.f + 4.f * float(c.clearance_weight));
    const int x = i % g.w, y = i / g.w;
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX[k], ny = y + DY[k];
      if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
      const int j = ny * g.w + nx;
      if (field[size_t(j)] == kInf) continue;
      if (k >= 4 && (field[size_t(y * g.w + nx)] == kInf || field[size_t(ny * g.w + x)] == kInf)) continue;
      const float q = it.f + DL[k] * 0.5f * (ci + field[size_t(j)]);
      if (q < out[size_t(j)]) {
        out[size_t(j)] = q;
        open.push({q, j});
      }
    }
  }
  // Tight cells next to reachable ones get a value too, so a robot standing there knows the way out. Every pass goes one cell
  // further and no more, otherwise the values would run through every narrow gap into the space behind it.
  std::vector<std::pair<int, float>> tight;
  for (int pass = 0; pass < int(std::ceil(c.inscribed / g.cell)); ++pass) {
    tight.clear();
    for (int i = 0; i < n; ++i) {
      if (out[size_t(i)] < kInf || g.state[i] == kObstacle || g.state[i] == kDrop || (g.state[i] == kUnknown && !c.allow_unknown)) continue;
      const int x = i % g.w, y = i / g.w;
      float b = kInf;
      for (int k = 0; k < 4; ++k) {
        const int nx = x + DX[k], ny = y + DY[k];
        if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
        b = std::min(b, out[size_t(ny * g.w + nx)]);
      }
      if (b < kInf) tight.emplace_back(i, b + 1.f + 4.f * float(c.clearance_weight));
    }
    for (const auto& t : tight) out[size_t(t.first)] = t.second;
  }
  for (float& v : out) v *= float(g.cell);
}

std::vector<Frontier> find_frontiers(const GridView& g, const V2& start, const GridPlannerConfig& cfg, int min_cells) {
  std::vector<Frontier> out;
  int sx, sy;
  if (!g.index(start, sx, sy)) return out;
  GridPlannerConfig c = cfg;
  c.allow_unknown = false;
  const int n = g.w * g.h;
  std::vector<float> cost(size_t(n), kInf);
  const CostField f(g, c, &start);
  std::priority_queue<Item> open;
  cost[size_t(sy * g.w + sx)] = 0;
  open.push({0.f, sy * g.w + sx});
  while (!open.empty()) {
    const Item it = open.top();
    open.pop();
    if (it.f > cost[size_t(it.i)]) continue;
    const int x = it.i % g.w, y = it.i / g.w;
    const float ci = std::min(f(it.i), 1.f + 4.f * float(c.clearance_weight));
    for (int k = 0; k < 8; ++k) {
      const int nx = x + DX[k], ny = y + DY[k];
      if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
      const int j = ny * g.w + nx;
      const float cj = f(j);
      if (cj == kInf) continue;
      const float q = it.f + DL[k] * 0.5f * (ci + cj);
      if (q < cost[size_t(j)]) {
        cost[size_t(j)] = q;
        open.push({q, j});
      }
    }
  }
  // A frontier cell is reachable, free and touches unknown space on at least two sides, which
  // suppresses single unobserved cells between distant scan lines.
  std::vector<uint8_t> mark(size_t(n), 0);
  for (int y = 1; y + 1 < g.h; ++y)
    for (int x = 1; x + 1 < g.w; ++x) {
      const int i = y * g.w + x;
      if (cost[size_t(i)] == kInf || g.state[i] != kFree) continue;
      int u = 0;
      for (int k = 0; k < 8; ++k) u += g.state[(y + DY[k]) * g.w + x + DX[k]] == kUnknown;
      mark[size_t(i)] = u >= 3;
    }
  std::vector<int> stack, members;
  for (int i = 0; i < n; ++i) {
    if (mark[size_t(i)] != 1) continue;
    members.clear();
    stack.assign(1, i);
    mark[size_t(i)] = 2;
    V2 sum = V2::Zero();
    while (!stack.empty()) {
      const int a = stack.back();
      stack.pop_back();
      members.push_back(a);
      sum += g.center(a);
      const int x = a % g.w, y = a / g.w;
      for (int dx = -2; dx <= 2; ++dx)
        for (int dy = -2; dy <= 2; ++dy) {
          const int nx = x + dx, ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
          const int j = ny * g.w + nx;
          if (mark[size_t(j)] == 1) {
            mark[size_t(j)] = 2;
            stack.push_back(j);
          }
        }
    }
    if (int(members.size()) < min_cells) continue;
    Frontier fr;
    fr.cells = int(members.size());
    fr.centroid = sum / double(members.size());
    double bd = 1e18;
    for (int a : members) {
      const double d = (g.center(a) - fr.centroid).squaredNorm();
      if (d < bd) bd = d, fr.point = g.center(a), fr.cost = double(cost[size_t(a)]) * g.cell;
    }
    out.push_back(fr);
  }
  std::sort(out.begin(), out.end(), [](const Frontier& a, const Frontier& b) { return a.cost < b.cost; });
  return out;
}

// ---------------------------------------------------------------------------------------------------------------------
// The local planner with the proposed "keep contact avoidable" as a switch. With c.avoid == false it does what the original does.
LocalResult plan_local(const GridView& g, const LocalRequest& q, const LocalPlannerConfig& c) {
  LocalResult best;
  const auto t0 = Clock::now();
  const float cell = float(g.cell), ox = float(g.origin.x()), oy = float(g.origin.y());
  auto sample = [&](const float* f, float px, float py, float outside) {
    const float x = (px - ox) / cell - 0.5f, y = (py - oy) / cell - 0.5f;
    const int xi = ifloor(x), yi = ifloor(y);
    if (xi < 0 || yi < 0 || xi + 1 >= g.w || yi + 1 >= g.h) return outside;
    const float fx = x - float(xi), fy = y - float(yi);
    const float* r = f + size_t(yi) * size_t(g.w) + size_t(xi);
    const float a = r[0], b = r[1], d = r[g.w], e = r[g.w + 1];
    if (!(a < kInf && b < kInf && d < kInf && e < kInf)) return std::min(std::min(a, b), std::min(d, e));
    return (a + fx * (b - a)) * (1 - fy) + (d + fx * (e - d)) * fy;
  };
  auto static_clearance = [&](float x, float y, float cy, float sy) {
    float m = kInf;
    for (const Disc& d : c.footprint)
      m = std::min(m, sample(g.esdf, x + cy * float(d.x) - sy * float(d.y), y + sy * float(d.x) + cy * float(d.y), 0.f) - float(d.r));
    return m;
  };
  struct Case {
    float x, y, vx, vy, r, w;
    int who;
    bool expected;
  };
  std::vector<Case> cases;
  int people = 0;
  for (const MovingDisc& o : q.moving) {
    const double s = std::hypot(o.sigma_v, c.person_sigma_v);
    const float k0 = float(1.0 - c.turn_case - c.stop_case);
    cases.push_back({float(o.p.x()), float(o.p.y()), float(o.v.x()), float(o.v.y()), float(o.r), 0.30f * k0, people, true});
    for (int ring = 1; ring <= 2; ++ring)
      for (int k = 0; k < 6; ++k) {
        const double a = (k + 0.5 * ring) * M_PI / 3, l = 1.1 * ring * s;
        cases.push_back({float(o.p.x()), float(o.p.y()), float(o.v.x() + l * std::cos(a)), float(o.v.y() + l * std::sin(a)), float(o.r), (ring == 1 ? 0.0638f : 0.0529f) * k0, people, false});
      }
    if (c.turn_case > 0) cases.push_back({float(o.p.x()), float(o.p.y()), float(-o.v.x()), float(-o.v.y()), float(o.r), float(c.turn_case), people, false});
    if (c.stop_case > 0) cases.push_back({float(o.p.x()), float(o.p.y()), 0.f, 0.f, float(o.r), float(c.stop_case), people, false});
    ++people;
  }
  const size_t N = cases.size();
  float hull_x = 0, hull_r = 0;
  {
    double lo = 1e9, hi = -1e9;
    for (const Disc& d : c.footprint) lo = std::min(lo, d.x - d.r), hi = std::max(hi, d.x + d.r);
    hull_x = float(0.5 * (lo + hi));
    for (const Disc& d : c.footprint) hull_r = std::max(hull_r, float(std::hypot(d.x - double(hull_x), d.y) + d.r));
  }
  const float gap = float(c.person_gap);
  std::vector<float> met(N);                      // time of the first contact, inf: none
  // Share of the cases that make contact at time t for the first time, and the clearance to the expected positions.
  auto meet = [&](float x, float y, float cy, float sy, float t, float& nominal) {
    const float hx = x + cy * hull_x, hy = y + sy * hull_x;
    float share = 0;
    nominal = kInf;
    for (size_t i = 0; i < N; ++i) {
      const Case& o = cases[i];
      const float mx = o.x + o.vx * t, my = o.y + o.vy * t, ex = mx - hx, ey = my - hy;
      const float far = hull_r + o.r + (o.expected ? 0.6f : gap);
      if ((met[i] < kInf && !o.expected) || ex * ex + ey * ey > far * far) continue;
      float near = kInf;
      for (const Disc& d : c.footprint) {
        const float dx = x + cy * float(d.x) - sy * float(d.y) - mx, dy = y + sy * float(d.x) + cy * float(d.y) - my;
        near = std::min(near, std::sqrt(dx * dx + dy * dy) - float(d.r) - o.r);
      }
      if (o.expected) nominal = std::min(nominal, near);
      if (near < gap && !(met[i] < kInf)) met[i] = t, share += o.w;
    }
    return share;
  };

  bool somebody_near = false;
  for (const MovingDisc& o : q.moving) somebody_near |= std::hypot(o.p.x() - q.pose.x(), o.p.y() - q.pose.y()) < c.soft_radius;
  const bool soft = c.soft_limit && somebody_near;
  const double vmax = std::min(c.max_vx, soft ? q.speed_limit : std::min(q.speed_limit, q.soft_speed));
  std::vector<double> vxs{0.0}, vys{0.0}, wzs;
  if (vmax >= c.min_speed)
    for (int i = 0; i + 1 < c.samples_vx; ++i) vxs.push_back(c.min_speed + (vmax - c.min_speed) * double(i) / double(std::max(1, c.samples_vx - 2)));
  if (c.min_vx < -0.01) vxs.push_back(c.min_vx);
  if (c.min_vx < -2 * c.min_speed) vxs.push_back(0.5 * c.min_vx);
  for (int i = 1; i <= c.samples_vy / 2; ++i)
    for (double k : {-1.0, 1.0}) vys.push_back(k * c.max_vy * std::pow(double(i) / (c.samples_vy / 2), 1.9));
  for (int i = 0; i < c.samples_wz; ++i) {
    const double s = 2.0 * i / std::max(1, c.samples_wz - 1) - 1.0;
    wzs.push_back(c.max_wz * (0.45 * s + 0.55 * s * std::fabs(s)));
  }
  const int steps = std::max(1, int(std::lround(c.horizon / c.dt)));
  const float start_cost = q.cost_to_go ? sample(q.cost_to_go, float(q.pose.x()), float(q.pose.y()), kInf) : 0.f;
  const int all_steps = q.moving.empty() ? steps : std::max(steps, int(std::lround(c.dynamic_horizon / c.dt)));
  const float c0 = static_clearance(float(q.pose.x()), float(q.pose.y()), float(std::cos(q.pose.z())), float(std::sin(q.pose.z())));
  auto unseen = [&](double x, double y, double cy, double sy) {
    for (const Disc& d : c.footprint) {
      const double px = x + cy * d.x - sy * d.y, py = y + sy * d.x + cy * d.y;
      if (std::hypot(px - q.pose.x(), py - q.pose.y()) < c.own_radius) continue;
      const int xi = ifloor(float((px - g.origin.x()) / g.cell)), yi = ifloor(float((py - g.origin.y()) / g.cell));
      if (xi < 0 || yi < 0 || xi >= g.w || yi >= g.h || g.state[size_t(yi) * size_t(g.w) + size_t(xi)] == 0) return true;
    }
    return false;
  };
  auto way_on = [&](double px, double py, double& direction) {
    int x = ifloor(float((px - g.origin.x()) / g.cell)), y = ifloor(float((py - g.origin.y()) / g.cell));
    auto value = [&](int i, int j) { return i < 0 || j < 0 || i >= g.w || j >= g.h ? kInf : q.cost_to_go[size_t(j) * size_t(g.w) + size_t(i)]; };
    const double reach = 0.5 / g.cell;
    double gone = 0;
    float v = value(x, y);
    while (gone < reach) {
      int bk = -1;
      float bv = v;
      for (int k = 0; k < 8; ++k) {
        const float n = value(x + DX[k], y + DY[k]);
        if (n >= bv || (k >= 4 && (value(x + DX[k], y) == kInf || value(x, y + DY[k]) == kInf))) continue;
        bv = n, bk = k;
      }
      if (bk < 0) break;
      x += DX[bk], y += DY[bk], v = bv, gone += double(DL[bk]);
    }
    if (gone < 3) return false;
    direction = std::atan2(g.origin.y() + (y + 0.5) * g.cell - py, g.origin.x() + (x + 0.5) * g.cell - px);
    return true;
  };

  // ---- dynamics shared by the rollouts of commands and of reactions
  struct State {
    double x, y, yaw, vx, vy, w;       // pose and velocity
    double sx, sy, sw;                 // what the safety gate lets through (series slew limit), if modelled
    bool hit;                          // stands in front of something static from now on
  };
  auto lag = [&](double cur, double cmd, double tau, double acc) {
    const double d = (cmd - cur) * (1.0 - std::exp(-c.dt / tau));
    return cur + std::clamp(d, -acc * c.dt, acc * c.dt);
  };
  auto gate = [&](double prev, double cmd, double a) {      // like SafetySupervisor: speeding up is limited, slowing down is not
    if (std::fabs(cmd) > std::fabs(prev) || cmd * prev < 0) return cmd * prev >= 0 ? prev + std::clamp(cmd - prev, -a * c.dt, a * c.dt) : std::clamp(cmd, -a * c.dt, a * c.dt);
    return cmd;
  };
  auto really = [&](double vx, double vy, double wz, double& tx, double& ty, double& tw) {
    tx = vx, ty = vy, tw = wz;
    if (vx != 0 || vy != 0 || wz != 0) {
      tx = std::clamp(vx - c.creep.x(), std::min(c.min_vx, 0.0), std::max(c.max_vx, vx)) + c.creep.x();
      ty = std::clamp(vy - c.creep.y(), -c.max_vy, c.max_vy) + c.creep.y();
      tw = std::clamp(wz - c.creep.z(), -c.max_wz, c.max_wz) + c.creep.z();
    }
    ty *= c.side_response;
    if (tx < 0) tx *= c.back_response;
  };
  auto advance = [&](const State& s, double tx, double ty, double tw) {
    State n = s;
    if (c.slew > 0) {
      n.sx = gate(s.sx, tx, c.slew), n.sy = gate(s.sy, ty, c.slew), n.sw = gate(s.sw, tw, 2.0);
      tx = n.sx, ty = n.sy, tw = n.sw;
    }
    n.vx = lag(s.vx, tx, c.lag_v, c.acc_x), n.vy = lag(s.vy, ty, c.lag_v, c.acc_y), n.w = lag(s.w, tw, c.lag_w, c.acc_w);
    const double mid = s.yaw + 0.5 * n.w * c.dt, cs = std::cos(mid), sn = std::sin(mid);
    n.x = s.x + (cs * n.vx - sn * n.vy) * c.dt, n.y = s.y + (sn * n.vx + cs * n.vy) * c.dt, n.yaw = s.yaw + n.w * c.dt;
    return n;
  };

  const int commit = std::clamp(int(std::lround(c.commit / c.dt)), 1, all_steps);
  struct Candidate {
    double vx, vy, wz, base, before, risk, ttc, contact;
    float min_clear, clear1;
    State at;                          // when the robot may decide anew
    std::vector<V3> traj;
    std::vector<float> met;
    size_t row;
  };
  std::vector<Candidate> cands;
  double best_score = 1e18;
  std::vector<V3> traj;
  traj.reserve(size_t(steps));
  for (double vx : vxs)
    for (double vy : vys)
      for (double wz : wzs) {
        if (vx < 0 && std::fabs(vy) > 1e-6 && std::fabs(wz) > 0.1) continue;
        if (const double v = std::hypot(vx, vy); v > 1e-6 && v < c.min_speed - 1e-6) continue;
        ++best.candidates;
        traj.clear();
        const float need = float(c.margin + c.margin_speed * std::max(0.0, std::hypot(vx, vy) - c.min_speed));
        const bool tight = c0 < float(c.margin);
        if (tight && std::hypot(vx, vy) > 2 * c.min_speed) continue;
        double tx, ty, tw;
        really(vx, vy, wz, tx, ty, tw);
        State s0{q.pose.x(), q.pose.y(), q.pose.z(), q.velocity.x(), q.velocity.y(), q.velocity.z(), q.velocity.x(), q.velocity.y(), q.velocity.z(), false};
        State at = s0;
        float min_clear = kInf, clear1 = c0;
        double ttc = c.horizon, contact = std::numeric_limits<double>::infinity(), clear_cost = 0, dyn_cost = 0, risk = 0;
        bool hit = false;
        std::fill(met.begin(), met.end(), kInf);
        for (int s = 0; s < all_steps; ++s) {
          const double t = (s + 1) * c.dt;
          if (!hit) {
            const State n = advance(s0, tx, ty, tw);
            s0.vx = n.vx, s0.vy = n.vy, s0.w = n.w, s0.sx = n.sx, s0.sy = n.sy, s0.sw = n.sw;
            if (s < steps) {
              const float cl = static_clearance(float(n.x), float(n.y), float(std::cos(n.yaw)), float(std::sin(n.yaw)));
              const float limit = !tight ? need : c0 > 0.f ? std::max(0.5f * c0, c0 - 0.01f) : std::min(need, c0 - 0.005f + 0.008f * float(std::max(0, s - 3)));
              min_clear = std::min(min_clear, cl);
              const double lack = std::clamp((c.comfortable - double(cl)) / c.comfortable, 0.0, 1.5);
              if (cl < limit || unseen(n.x, n.y, std::cos(n.yaw), std::sin(n.yaw))) {
                hit = true;
                ttc = t;
                if (traj.empty()) traj.emplace_back(s0.x, s0.y, s0.yaw);
                if (tight) clear_cost += lack * lack * (c.horizon - s * c.dt);
              } else {
                clear_cost += lack * lack * c.dt;
                if (s < commit) clear1 = cl;
              }
            }
            if (!hit) {
              s0.x = n.x, s0.y = n.y, s0.yaw = n.yaw;
              if (s < steps) traj.emplace_back(s0.x, s0.y, s0.yaw);
            }
          }
          if (!q.moving.empty()) {
            float m;
            const double share = double(meet(float(s0.x), float(s0.y), float(std::cos(s0.yaw)), float(std::sin(s0.yaw)), float(t), m));
            const bool standing = hit || std::hypot(s0.vx, s0.vy) < 0.05;
            risk += share * std::clamp(1.0 - (t - 1.5) / 3.6, 0.25, 1.0) * (standing ? 0.6 : 1.0);
            if (m < 0.f) contact = std::min(contact, t);
            const double ld = std::clamp((0.6 - double(m)) / 0.6, 0.0, 1.0);
            dyn_cost += ld * ld * c.dt;
          } else if (hit) {
            break;
          }
          if (s + 1 == commit) {
            at = s0;
            if (hit) at.vx = at.vy = at.w = at.sx = at.sy = at.sw = 0;       // it has stopped in front of something
            at.hit = false;
          }
        }
        const double speed = std::hypot(vx, vy);
        const double stop_time = q.age + c.stop_reaction + speed / (2 * c.decel);
        if (hit && ttc <= std::max(stop_time, 2 * c.dt) && speed > 1e-6) continue;
        ++best.admissible;

        const V3& e = traj.back();
        double goal_cost = 0, heading = 0;
        if (q.cost_to_go) {
          const float ce = sample(q.cost_to_go, float(e.x()), float(e.y()), start_cost + 2.f);
          goal_cost = double(std::min(ce, start_cost + 3.f) - (start_cost < kInf ? start_cost : 0.f));
          if (!(ce < kInf)) goal_cost = 3.0;
          double way;
          if (q.goal_distance > 0.6 && way_on(e.x(), e.y(), way)) heading = 1.0 - std::cos(way - e.z());
        }
        if (q.goal_distance <= 0.6 && std::isfinite(q.goal_yaw)) heading = 1.0 - std::cos(q.goal_yaw - e.z());
        double ref = 0;
        const double miss = hit ? (c.horizon - ttc) / c.horizon : 0.0;
        const double score = c.w_goal * goal_cost + c.w_heading * heading + c.w_clearance * clear_cost / c.horizon * 2.0 +
                             c.w_dynamic * dyn_cost / c.dynamic_horizon * 2.0 +
                             c.w_dynamic_hit * risk + c.w_reference * ref + 1.5 * miss +
                             c.w_smooth * (std::fabs(vx - q.velocity.x()) + 0.6 * std::fabs(wz - q.velocity.z())) +
                             c.w_lateral * std::fabs(vy) + (vx < 0 ? c.w_backward * (0.3 - vx) : 0.0) +
                             (soft ? c.w_limit * std::max(0.0, speed - std::min(q.soft_speed, 1e6)) : 0.0);
        const float nan = std::numeric_limits<float>::quiet_NaN();
        if (c.explain)
          best.table.push_back({float(vx), float(vy), float(wz), float(score), float(goal_cost), float(heading), float(clear_cost / c.horizon * 2.0), float(miss), min_clear, float(risk), float(dyn_cost / c.dynamic_horizon * 2.0), c.avoid ? nan : 0.f});
        if (c.avoid && N) {
          double before = 0;
          for (size_t i = 0; i < N; ++i)
            if (met[i] <= float(commit * c.dt) + 1e-4f) before += double(cases[i].w);
          cands.push_back({vx, vy, wz, score, before, risk, ttc, contact, min_clear, clear1, at, traj, met, best.table.empty() ? 0 : best.table.size() - 1});
          continue;
        }
        if (score < best_score) {
          best_score = score;
          best.feasible = true;
          best.command = V3(vx, vy, wz);
          best.score = score;
          best.clearance = double(min_clear);
          best.time_to_collision = ttc;
          best.time_to_contact = contact;
          best.trajectory = traj;
        }
      }

  if (c.avoid && N && !cands.empty()) {
    // The commands with the lowest other costs first, so that the bound is as sharp as possible.
    std::vector<int> order(cands.size());
    for (size_t i = 0; i < order.size(); ++i) order[i] = int(i);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return cands[size_t(a)].base + c.w_avoid * cands[size_t(a)].before < cands[size_t(b)].base + c.w_avoid * cands[size_t(b)].before; });
    const double fast = c.reactions_limited ? vmax : c.max_vx, back = c.min_vx, side = c.max_vy;
    const double R[9][2] = {{0, 0}, {fast, 0}, {fast, side}, {fast, -side}, {0, side}, {0, -side}, {back, 0}, {back, side}, {back, -side}};
    std::vector<uint8_t> open(N), touched(N);
    std::vector<uint8_t> runs_into(size_t(people), 0);
    for (int k : order) {
      const Candidate& a = cands[size_t(k)];
      const double floor = a.base + c.w_avoid * a.before;
      if (c.prune && floor >= best_score) break;
      ++best.evaluated;
      // Cases that are still open: they make contact later if the robot just goes on.
      int left = 0;
      std::fill(runs_into.begin(), runs_into.end(), 0);
      int into = 0;
      for (size_t i = 0; i < N; ++i)
        if (cases[i].expected && a.met[i] < kInf) runs_into[size_t(cases[i].who)] = 1, ++into;
      for (size_t i = 0; i < N; ++i) {
        const bool early = a.met[i] <= float(commit * c.dt) + 1e-4f;
        const bool other = c.joint && into - int(runs_into[size_t(cases[i].who)]) > 0;     // going on runs into somebody else
        open[i] = !early && (a.met[i] < kInf || other || !c.own_first);
        left += open[i];
      }
      for (int r = 0; r < 9 && left > 0; ++r) {
        const double rx = R[r][0], ry = R[r][1], speed = std::hypot(rx, ry);
        if (speed > 0 && speed < c.min_speed - 1e-6) continue;
        ++best.rollouts;
        double tx, ty, tw;
        really(rx, ry, 0.0, tx, ty, tw);
        const float need = std::min(float(c.margin + c.margin_speed * std::max(0.0, speed - c.min_speed)), a.clear1 - 0.01f);
        State s = a.at;
        std::fill(touched.begin(), touched.end(), 0);
        for (int n = commit; n < all_steps; ++n) {
          if (!s.hit) {
            State e = advance(s, tx, ty, tw);
            const float cy = float(std::cos(e.yaw)), sy = float(std::sin(e.yaw));
            if (static_clearance(float(e.x), float(e.y), cy, sy) < need || unseen(e.x, e.y, cy, sy)) s.hit = true;
            else s = e;
          }
          const float t = float((n + 1) * c.dt), cy = float(std::cos(s.yaw)), sy = float(std::sin(s.yaw));
          const float x = float(s.x), y = float(s.y), hx = x + cy * hull_x, hy = y + sy * hull_x;
          for (size_t i = 0; i < N; ++i) {
            const Case& o = cases[i];
            if (touched[i] || !(open[i] || (c.joint && o.expected))) continue;
            const float mx = o.x + o.vx * t, my = o.y + o.vy * t, ex = mx - hx, ey = my - hy, far = hull_r + o.r + gap;
            if (ex * ex + ey * ey > far * far) continue;
            for (const Disc& d : c.footprint) {
              const float dx = x + cy * float(d.x) - sy * float(d.y) - mx, dy = y + sy * float(d.x) + cy * float(d.y) - my;
              const float lim = float(d.r) + o.r + gap;
              if (dx * dx + dy * dy < lim * lim) {
                touched[i] = 1;
                break;
              }
            }
          }
        }
        std::fill(runs_into.begin(), runs_into.end(), 0);
        into = 0;
        if (c.joint)
          for (size_t i = 0; i < N; ++i)
            if (cases[i].expected && touched[i]) runs_into[size_t(cases[i].who)] = 1, ++into;
        for (size_t i = 0; i < N; ++i)
          if (open[i] && !touched[i] && !(c.joint && into - int(runs_into[size_t(cases[i].who)]) > 0)) open[i] = 0, --left;
      }
      double share = a.before;
      for (size_t i = 0; i < N; ++i)
        if (open[i]) share += double(cases[i].w);
      const double score = a.base + c.w_avoid * share;
      if (c.explain) best.table[a.row][3] = float(score), best.table[a.row][11] = float(share);
      if (score < best_score) {
        best_score = score;
        best.feasible = true;
        best.command = V3(a.vx, a.vy, a.wz);
        best.score = score;
        best.clearance = double(a.min_clear);
        best.time_to_collision = a.ttc;
        best.time_to_contact = a.contact;
        best.trajectory = a.traj;
        best.unavoidable = share;
      }
    }
  }
  best.ms = ms_since(t0);
  return best;
}

}  // namespace g1rt
