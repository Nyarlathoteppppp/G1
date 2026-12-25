#include "g1rt/planner.hpp"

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

LocalResult plan_local(const GridView& g, const LocalRequest& q, const LocalPlannerConfig& c) {
  LocalResult best;
  const auto t0 = Clock::now();
  const float cell = float(g.cell), ox = float(g.origin.x()), oy = float(g.origin.y());
  // Bilinear lookup of a layer; outside the window the value `outside` is used.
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
  // Nobody knows how a person will go on. The velocity, with the uncertainty of the tracker and of people themselves, is
  // therefore represented by 13 cases (exact for polynomials up to the fifth degree), and a command is judged by the
  // share of the cases in which it leads to contact. One position with an uncertainty that grows with time cannot tell
  // a command that evades most of the cases from one that evades none.
  struct Case {
    float x, y, vx, vy, r, w;
  };
  std::vector<Case> cases;
  for (const MovingDisc& o : q.moving) {
    const double s = std::hypot(o.sigma_v, c.person_sigma_v);
    cases.push_back({float(o.p.x()), float(o.p.y()), float(o.v.x()), float(o.v.y()), float(o.r), 0.30f});
    for (int ring = 1; ring <= 2; ++ring)
      for (int k = 0; k < 6; ++k) {
        const double a = (k + 0.5 * ring) * M_PI / 3, l = 1.1 * ring * s;
        cases.push_back({float(o.p.x()), float(o.p.y()), float(o.v.x() + l * std::cos(a)), float(o.v.y() + l * std::sin(a)), float(o.r), ring == 1 ? 0.0638f : 0.0529f});
      }
  }
  float hull_x = 0, hull_r = 0;  // one disc around the footprint, to reject most cases quickly
  {
    double lo = 1e9, hi = -1e9;
    for (const Disc& d : c.footprint) lo = std::min(lo, d.x - d.r), hi = std::max(hi, d.x + d.r);
    hull_x = float(0.5 * (lo + hi));
    for (const Disc& d : c.footprint) hull_r = std::max(hull_r, float(std::hypot(d.x - double(hull_x), d.y) + d.r));
  }
  const float gap = float(c.person_gap);
  std::vector<uint8_t> met(cases.size());
  // First-order response with an acceleration limit, like a walking controller.
  struct Motion {
    double x, y, yaw, vx, vy, w;
  };
  auto advance = [&](Motion m, double vx, double vy, double wz, double dt) {
    auto lag = [&](double cur, double cmd, double tau, double acc) {
      return cur + std::clamp((cmd - cur) * (1.0 - std::exp(-dt / tau)), -acc * dt, acc * dt);
    };
    m.vx = lag(m.vx, vx, c.lag_v, c.acc_x), m.vy = lag(m.vy, vy, c.lag_v, c.acc_y), m.w = lag(m.w, wz, c.lag_w, c.acc_w);
    const double mid = m.yaw + 0.5 * m.w * dt, cs = std::cos(mid), sn = std::sin(mid);
    m.x += (cs * m.vx - sn * m.vy) * dt, m.y += (sn * m.vx + cs * m.vy) * dt, m.yaw += m.w * dt;
    return m;
  };
  // Share of the cases that make contact at time t for the first time, and the clearance to the expected positions.
  auto meet = [&](float x, float y, float cy, float sy, float t, float& nominal) {
    const float hx = x + cy * hull_x, hy = y + sy * hull_x;
    float share = 0;
    nominal = kInf;
    for (size_t i = 0; i < cases.size(); ++i) {
      const Case& o = cases[i];
      const float mx = o.x + o.vx * t, my = o.y + o.vy * t, ex = mx - hx, ey = my - hy;
      const bool expected = i % 13 == 0;
      const float far = hull_r + o.r + (expected ? 0.6f : gap);
      if ((met[i] && !expected) || ex * ex + ey * ey > far * far) continue;
      float near = kInf;
      for (const Disc& d : c.footprint) {
        const float dx = x + cy * float(d.x) - sy * float(d.y) - mx, dy = y + sy * float(d.x) + cy * float(d.y) - my;
        near = std::min(near, std::sqrt(dx * dx + dy * dy) - float(d.r) - o.r);
      }
      if (expected) nominal = std::min(nominal, near);
      if (near < gap && !met[i]) met[i] = 1, share += o.w;
    }
    return share;
  };

  // There is no common speed limit from the distance ahead: each command is judged by the way it leads. Otherwise a
  // robot that faces a wall could not walk along it or away from it.
  const bool escape = c.w_trapped > 0 && !q.moving.empty();
  const double vmax = escape ? c.max_vx : std::min(c.max_vx, q.speed_limit);
  std::vector<double> vxs{0.0}, vys{0.0}, wzs;
  if (vmax >= c.min_speed)
    for (int i = 0; i + 1 < c.samples_vx; ++i) vxs.push_back(c.min_speed + (vmax - c.min_speed) * double(i) / double(std::max(1, c.samples_vx - 2)));
  if (c.min_vx < -0.01) vxs.push_back(c.min_vx);
  if (c.min_vx < -2 * c.min_speed) vxs.push_back(0.5 * c.min_vx);
  // Finer for small shifts, which centre the robot in a narrow place; the largest one is for getting out of the way.
  for (int i = 1; i <= c.samples_vy / 2; ++i)
    for (double k : {-1.0, 1.0}) vys.push_back(k * c.max_vy * std::pow(double(i) / (c.samples_vy / 2), 1.9));
  for (int i = 0; i < c.samples_wz; ++i) {
    const double s = 2.0 * i / std::max(1, c.samples_wz - 1) - 1.0;
    wzs.push_back(c.max_wz * (0.45 * s + 0.55 * s * std::fabs(s)));  // finer around straight walking
  }
  const int steps = std::max(1, int(std::lround(c.horizon / c.dt)));
  const float start_cost = q.cost_to_go ? sample(q.cost_to_go, float(q.pose.x()), float(q.pose.y()), kInf) : 0.f;

  const int all_steps = q.moving.empty() ? steps : std::max(steps, int(std::lround(c.dynamic_horizon / c.dt)));
  // Every rollout starts from the same pose, so its first clearance does not depend on the command.
  const float c0 = static_clearance(float(q.pose.x()), float(q.pose.y()), float(std::cos(q.pose.z())), float(std::sin(q.pose.z())));
  // Nobody has seen the floor there: as bad as an obstacle, except in the shadow of the robot itself.
  auto unseen = [&](double x, double y, double cy, double sy) {
    for (const Disc& d : c.footprint) {
      const double px = x + cy * d.x - sy * d.y, py = y + sy * d.x + cy * d.y;
      if (std::hypot(px - q.pose.x(), py - q.pose.y()) < c.own_radius) continue;
      const int xi = ifloor(float((px - g.origin.x()) / g.cell)), yi = ifloor(float((py - g.origin.y()) / g.cell));
      if (xi < 0 || yi < 0 || xi >= g.w || yi >= g.h || g.state[size_t(yi) * size_t(g.w) + size_t(xi)] == 0) return true;
    }
    return false;
  };

  // When the robot has followed a command for the commit time, it knows better how everybody goes on. In every case it can then
  // choose what to do. `met_early`: contact before that; `met`: contact if it goes on with the same command.
  const int commit = std::clamp(int(std::lround(c.commit_time / c.dt)), 1, all_steps);
  std::vector<uint8_t> met_early(cases.size()), touched(cases.size()), blocked(q.moving.size());
  std::vector<size_t> open;
  std::vector<std::array<double, 2>> reactions = {{0, 0}, {c.max_vx, 0}, {c.min_vx, 0}, {0, c.max_vy}, {0, -c.max_vy},
                                                  {c.max_vx, c.max_vy}, {c.max_vx, -c.max_vy}, {c.min_vx, c.max_vy}, {c.min_vx, -c.max_vy}};
  auto trapped = [&](const Motion& from, bool stuck, double share) {
    open.clear();
    for (size_t i = 0; i < cases.size(); ++i)
      if (met[i] && !met_early[i]) open.push_back(i);
    for (size_t k = 0; k < reactions.size() && !open.empty(); ++k) {
      const auto [vx, vy] = reactions[k];
      const float need = float(c.margin + c.margin_speed * std::max(0.0, std::hypot(vx, vy) - c.min_speed));
      std::fill(touched.begin(), touched.end(), 0), std::fill(blocked.begin(), blocked.end(), 0);
      Motion m = from;
      bool stands = stuck;
      for (int s = commit; s < all_steps; s += 2) {
        const double t = std::min(s + 2, all_steps) * c.dt;
        if (!stands) {
          const Motion n = advance(m, vx, vy, 0, 2 * c.dt);
          stands = static_clearance(float(n.x), float(n.y), float(std::cos(n.yaw)), float(std::sin(n.yaw))) < need || unseen(n.x, n.y, std::cos(n.yaw), std::sin(n.yaw));
          if (!stands) m = n;
        }
        const float cy = float(std::cos(m.yaw)), sy = float(std::sin(m.yaw)), hx = float(m.x) + cy * hull_x, hy = float(m.y) + sy * hull_x;
        auto touches = [&](const Case& o) {
          const float mx = o.x + o.vx * float(t), my = o.y + o.vy * float(t), far = hull_r + o.r + gap;
          if ((mx - hx) * (mx - hx) + (my - hy) * (my - hy) > far * far) return false;
          for (const Disc& d : c.footprint) {
            const float dx = float(m.x) + cy * float(d.x) - sy * float(d.y) - mx, dy = float(m.y) + sy * float(d.x) + cy * float(d.y) - my, r = float(d.r) + o.r + gap;
            if (dx * dx + dy * dy < r * r) return true;
          }
          return false;
        };
        for (size_t i : open) touched[i] = touched[i] || touches(cases[i]);
        // What helps against one person must not lead into another one.
        for (size_t p = 0; q.moving.size() > 1 && p < q.moving.size(); ++p) blocked[p] = blocked[p] || (!met_early[13 * p] && touches(cases[13 * p]));
      }
      const auto helps = [&](size_t i) {
        for (size_t p = 0; p < blocked.size(); ++p)
          if (blocked[p] && p != i / 13) return false;
        return !touched[i];
      };
      const size_t before = open.size();
      open.erase(std::remove_if(open.begin(), open.end(), helps), open.end());
      if (k && open.size() < before) std::swap(reactions[k], reactions[k - 1]);   // what has helped is tried sooner for the next command
    }
    for (size_t i : open) share += double(cases[i].w);
    return share;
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

  double best_score = 1e18;
  std::vector<V3> traj;
  traj.reserve(size_t(steps));
  for (double vx : vxs)
    for (double vy : vys)
      for (double wz : wzs) {
        if (vx < 0 && std::fabs(vy) > 1e-6 && std::fabs(wz) > 0.1) continue;    // stepping back at an angle, but not in a curve
        if (const double v = std::hypot(vx, vy); v > 1e-6 && v < c.min_speed - 1e-6) continue;
        ++best.candidates;
        traj.clear();
        const float need = float(c.margin + c.margin_speed * std::max(0.0, std::hypot(vx, vy) - c.min_speed));
        // Closer to something than the smallest margin, the robot may still move slowly as long as the gap does not get
        // smaller; when it already touches something in the map, only motion that gets away from it is allowed.
        const bool tight = c0 < float(c.margin);
        if (tight && std::hypot(vx, vy) > 2 * c.min_speed) continue;
        double tx = vx, ty = vy, tw = wz;           // what the robot will really do with this command
        if (vx != 0 || vy != 0 || wz != 0) {
          tx = std::clamp(vx - c.creep.x(), std::min(c.min_vx, 0.0), std::max(c.max_vx, vx)) + c.creep.x();
          ty = std::clamp(vy - c.creep.y(), -c.max_vy, c.max_vy) + c.creep.y();
          tw = std::clamp(wz - c.creep.z(), -c.max_wz, c.max_wz) + c.creep.z();
        }
        Motion now{q.pose.x(), q.pose.y(), q.pose.z(), q.velocity.x(), q.velocity.y(), q.velocity.z()}, then = now;
        bool stuck = false;
        double early = 0;
        float min_clear = kInf;
        double ttc = c.horizon, contact = std::numeric_limits<double>::infinity(), clear_cost = 0, dyn_cost = 0, risk = 0;
        bool hit = false;
        std::fill(met.begin(), met.end(), 0);
        for (int s = 0; s < all_steps; ++s) {
          const double t = (s + 1) * c.dt;
          if (!hit) {
            const auto [nx, ny, na, cvx, cvy, cw] = advance(now, tx, ty, tw, c.dt);
            if (s < steps) {
              const float cl = static_clearance(float(nx), float(ny), float(std::cos(na)), float(std::sin(na)));
              // From within an obstacle: away from it, after half a second in which the walk gets going.
              const float limit = !tight ? need : c0 > 0.f ? std::max(0.5f * c0, c0 - 0.01f) : std::min(need, c0 - 0.005f + 0.008f * float(std::max(0, s - 3)));
              min_clear = std::min(min_clear, cl);
              const double lack = std::clamp((c.comfortable - double(cl)) / c.comfortable, 0.0, 1.5);
              if (cl < limit || unseen(nx, ny, std::cos(na), std::sin(na))) {  // it will have to stop in front of this; for moving objects it stands here from now on
                hit = true;
                ttc = t;
                if (traj.empty()) traj.emplace_back(now.x, now.y, now.yaw);
                // Then it stays in the tight place. Otherwise a turn that touches at once would cost less than walking away.
                if (tight) clear_cost += lack * lack * (c.horizon - s * c.dt);
              } else {
                clear_cost += lack * lack * c.dt;
              }
            }
            if (!hit) {
              now = {nx, ny, na, cvx, cvy, cw};
              if (s < steps) traj.emplace_back(nx, ny, na);
            }
          }
          if (!q.moving.empty()) {
            float m;
            const double share = double(meet(float(now.x), float(now.y), float(std::cos(now.yaw)), float(std::sin(now.yaw)), float(t), m));
            if (s < commit) early += share;
            if (s + 1 == commit) then = now, stuck = hit, met_early = met;
            // Sooner is worse, because later there is still time to decide otherwise; and walking into somebody is worse
            // than being run into while standing.
            const bool standing = hit || std::hypot(now.vx, now.vy) < 0.05;
            risk += share * std::clamp(1.0 - (t - 1.5) / 3.6, 0.25, 1.0) * (standing ? 0.6 : 1.0);
            if (m < 0.f) contact = std::min(contact, t);
            const double ld = std::clamp((0.6 - double(m)) / 0.6, 0.0, 1.0);
            dyn_cost += ld * ld * c.dt;
          } else if (hit) {
            break;
          }
        }
        // Admissible only if the robot could still stop before the predicted contact with the static world.
        // Contacts with moving objects are never a reason to do nothing: the least bad command is needed.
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
          // Where the way continues from the end of the rollout. Following the field cell by cell never looks through a
          // wall, which the lowest value on a ring around the robot does.
          double way;
          if (q.goal_distance > 0.6 && way_on(e.x(), e.y(), way)) heading = 1.0 - std::cos(way - e.z());
        }
        if (q.goal_distance <= 0.6 && std::isfinite(q.goal_yaw)) heading = 1.0 - std::cos(q.goal_yaw - e.z());
        double ref = 0;
        if (q.reference.size() >= 2) {
          for (size_t k = 1; k < traj.size(); k += 3) {
            double bd = 1e9;
            const V2 p(traj[k].x(), traj[k].y());
            for (size_t s = 1; s < q.reference.size(); ++s) {
              const V2 a = q.reference[s - 1], d = q.reference[s] - a;
              const double l2 = d.squaredNorm(), u = l2 > 1e-9 ? std::clamp((p - a).dot(d) / l2, 0.0, 1.0) : 0.0;
              bd = std::min(bd, (p - a - u * d).norm());
            }
            ref += std::min(bd, 1.0);
          }
          ref /= double(std::max<size_t>(1, (traj.size() + 1) / 3));
        }
        const double miss = hit ? (c.horizon - ttc) / c.horizon : 0.0;  // will need replanning later
        double score = c.w_goal * goal_cost + c.w_heading * heading + c.w_clearance * clear_cost / c.horizon * 2.0 +
                             c.w_dynamic * dyn_cost / c.dynamic_horizon * 2.0 +
                             c.w_dynamic_hit * risk + c.w_reference * ref + 1.5 * miss +
                             c.w_smooth * (std::fabs(vx - q.velocity.x()) + 0.6 * std::fabs(wz - q.velocity.z())) +
                             c.w_lateral * std::fabs(vy) + (vx < 0 ? c.w_backward * (0.3 - vx) : 0.0);
        double caught = -1;
        if (escape) {
          score += c.w_haste * std::max(0.0, vx - q.speed_limit);
          if (c.explain || score + c.w_trapped * early < best_score) caught = trapped(then, stuck, early), score += c.w_trapped * caught;
          else continue;
        }
        if (c.explain)
          best.table.push_back({float(vx), float(vy), float(wz), float(score), float(goal_cost), float(heading), float(clear_cost / c.horizon * 2.0), float(miss), min_clear, float(risk), float(dyn_cost / c.dynamic_horizon * 2.0), float(caught)});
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
  best.ms = ms_since(t0);
  return best;
}

}  // namespace g1rt
