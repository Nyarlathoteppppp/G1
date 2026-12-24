#include "g1rt/planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <stdexcept>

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
  float hull_x = 0, hull_r = 0;  // one disc around the footprint, to reject most cases quickly
  {
    double lo = 1e9, hi = -1e9;
    for (const Disc& d : c.footprint) lo = std::min(lo, d.x - d.r), hi = std::max(hi, d.x + d.r);
    hull_x = float(0.5 * (lo + hi));
    for (const Disc& d : c.footprint) hull_r = std::max(hull_r, float(std::hypot(d.x - double(hull_x), d.y) + d.r));
  }
  // Nobody knows how a person will go on. The velocity, with the uncertainty of the tracker and of people themselves, is
  // therefore represented by 13 cases (exact for polynomials up to the fifth degree), and a command is judged by the
  // share of the cases in which it leads to contact. One position with an uncertainty that grows with time cannot tell
  // a command that evades most of the cases from one that evades none.
  constexpr size_t CASES = 14;             // the last one: he turns round
  struct Person {
    float x, y, vx, vy, r, spread;         // spread: how far the velocity of a case differs from the expected one at most
    double turning;                        // for how long he has been turning round, if that is why he has slowed down [s]
  };
  // Nobody turns round at once. How far he is on the way back then, `t` from now, in seconds of walking.
  auto back = [&](const Person& o, double t) {
    auto gone = [&](double s) { return s < c.turn_time ? s - s * s / c.turn_time : c.turn_time - s; };
    return gone(o.turning) - gone(o.turning + t);
  };
  struct Case {
    float vx, vy, w;
  };
  std::vector<Person> people;
  std::vector<Case> cases;                 // CASES for everybody, the expected one first
  for (const MovingDisc& o : q.moving) {
    const double s = std::hypot(o.sigma_v, c.person_sigma_v);
    // Too far away to come close before the end of the prediction, whatever both of them do?
    bool close = false;
    // Who has lost speed may be turning round. Which part of the turn is done then follows from the speed, and it is also how likely
    // that is. Who never had any speed goes anywhere: that is in his uncertainty.
    const bool walks = o.gait.norm() > 0.3;
    const double done = walks ? 0.5 - 0.5 * std::clamp(o.v.dot(o.gait) / o.gait.squaredNorm(), -1.0, 1.0) : 0.0, turn = walks ? c.p_turn + (1 - c.p_turn) * done : 0.0;
    const Person person{float(o.p.x()), float(o.p.y()), float(o.v.x()), float(o.v.y()), float(o.r), float(2.2 * s), done * c.turn_time};
    for (double t = 0; t < c.dynamic_horizon + c.dt && !close; t += c.dt)
      for (bool turns : {false, true}) {
        const double free = (o.p + (turns ? V2(-back(person, t) * o.gait) : V2(t * o.v)) - q.pose.head<2>()).norm() - (2 * double(hull_r) + o.r + 0.6 + std::hypot(c.max_vx, c.max_vy) * t);
        close |= turns ? turn > 0 && free < 0 : free < 2.2 * s * t;
      }
    if (!close) continue;
    const float on = float(1 - turn);
    people.push_back(person);
    cases.push_back({float(o.v.x()), float(o.v.y()), 0.30f * on});
    for (int ring = 1; ring <= 2; ++ring)
      for (int k = 0; k < 6; ++k) {
        const double a = (k + 0.5 * ring) * M_PI / 3, l = 1.1 * ring * s;
        cases.push_back({float(o.v.x() + l * std::cos(a)), float(o.v.y() + l * std::sin(a)), (ring == 1 ? 0.0638f : 0.0529f) * on});
      }
    cases.push_back({float(-o.gait.x()), float(-o.gait.y()), float(turn)});
  }
  // The discs of the footprint at one pose, always eight (the last one is repeated): the compiler works on four or eight at once.
  constexpr int LANES = 8;
  struct Outline {
    float x[LANES], y[LANES];
  };
  if (c.footprint.empty() || c.footprint.size() > size_t(LANES)) throw std::invalid_argument("the footprint needs 1 to 8 discs");
  Outline shape;
  float radius[LANES];
  for (int l = 0; l < LANES; ++l) {
    const Disc& d = c.footprint[std::min(size_t(l), c.footprint.size() - 1)];
    shape.x[l] = float(d.x), shape.y[l] = float(d.y), radius[l] = float(d.r);
  }
  auto outline = [&](double x, double y, double cs, double sn) {
    Outline o;
    const float px = float(x), py = float(y), cy = float(cs), sy = float(sn);
    for (int l = 0; l < LANES; ++l) o.x[l] = px + cy * shape.x[l] - sy * shape.y[l], o.y[l] = py + sy * shape.x[l] + cy * shape.y[l];
    return o;
  };
  // Gap between the footprint and a point, from the squared distances of the centres of its discs.
  auto smallest = [&](const float* d2) {
    float near = kInf;
    for (int l = 0; l < LANES; ++l) near = std::min(near, std::sqrt(d2[l]) - radius[l]);
    return near;
  };
  auto gap_to = [&](const Outline& o, float x, float y) {
    float d2[LANES];
    for (int l = 0; l < LANES; ++l) d2[l] = (o.x[l] - x) * (o.x[l] - x) + (o.y[l] - y) * (o.y[l] - y);
    return smallest(d2);
  };
  const float gap = float(c.person_gap);
  // How bad it is to come this close to somebody: nothing from the wanted gap on, nearly the worst as soon as the outlines overlap,
  // and still worse the deeper they do. Without this slope there would be no reason to dodge when contact cannot be ruled out.
  auto harm = [&](float near) { return 0.85f * std::clamp((gap - near) / (gap + 0.05f), 0.f, 1.f) + 0.15f * std::clamp((-0.05f - near) / 0.4f, 0.f, 1.f); };
  // The safety gate lets the command grow slowly, the walking controller follows it with a first-order lag and a limited acceleration.
  struct Motion {
    double x, y, yaw, vx, vy, w, cs, sn;   // cs, sn: of the yaw
    V3 told;                               // what the gate has let through so far
  };
  struct Pace {
    double dt, v, w;                       // step, and which part of a difference in speed is gone after it
  };
  const auto pace = [&](double dt) { return Pace{dt, 1.0 - std::exp(-dt / c.lag_v), 1.0 - std::exp(-dt / c.lag_w)}; };
  // `aim` is what the caller will send: the command without what the robot does by itself.
  auto send = [&](double vx, double vy, double wz) {
    if (vx == 0 && vy == 0 && wz == 0) return V3(0, 0, 0);
    return V3(std::clamp(vx - c.creep.x(), std::min(c.min_vx, 0.0), std::max(c.max_vx, vx)), std::clamp(vy - c.creep.y(), -c.max_vy, c.max_vy), std::clamp(wz - c.creep.z(), -c.max_wz, c.max_wz));
  };
  auto advance = [&](Motion m, const V3& aim, const Pace& p) {
    double told[3];                        // on average during this step; a command that gets smaller is let through at once
    for (int i = 0; i < 3; ++i) {
      const double before = m.told[i], want = aim[i], most = (i == 2 ? c.release_w : c.release_v) * p.dt;
      const double from = before * want < 0 ? 0.0 : before;
      const bool grows = std::fabs(want) > std::fabs(from);
      m.told[i] = grows ? from + std::clamp(want - from, -most, most) : want;
      told[i] = grows ? 0.5 * (from + m.told[i]) : want;
    }
    const bool stands = m.told.isZero(0);  // and does not creep
    auto lag = [&](double cur, double cmd, double part, double acc) { return cur + std::clamp((cmd - cur) * part, -acc * p.dt, acc * p.dt); };
    m.vx = lag(m.vx, stands ? 0.0 : (told[0] < 0 ? c.gain_back : 1.0) * told[0] + c.creep.x(), p.v, c.acc_x);
    m.vy = lag(m.vy, stands ? 0.0 : c.gain_side * told[1] + c.creep.y(), p.v, c.acc_y);
    m.w = lag(m.w, stands ? 0.0 : told[2] + c.creep.z(), p.w, c.acc_w);
    const double h = 0.5 * m.w * p.dt, ch = 1.0 - 0.5 * h * h, sh = h * (1.0 - h * h / 6.0);   // half of the turn, a few degrees
    auto turn = [&] {
      const double cs = ch * m.cs - sh * m.sn;
      m.sn = ch * m.sn + sh * m.cs, m.cs = cs;
    };
    turn();
    m.x += (m.cs * m.vx - m.sn * m.vy) * p.dt, m.y += (m.sn * m.vx + m.cs * m.vy) * p.dt, m.yaw += m.w * p.dt;
    turn();
    return m;
  };
  // There is no common speed limit from the distance ahead: each command is judged by the way it leads. Otherwise a
  // robot that faces a wall could not walk along it or away from it.
  const bool escape = c.w_trapped > 0 && !people.empty();
  const V3 last = q.decided.value_or(V3::Zero());
  const double reluctance = q.decided ? c.w_change * std::clamp(1 - q.decided_for / c.change_time, 0.0, 1.0) : 0.0;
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

  const int all_steps = people.empty() ? steps : std::max(steps, int(std::lround(c.dynamic_horizon / c.dt)));
  const Motion start{q.pose.x(), q.pose.y(), q.pose.z(), q.velocity.x(), q.velocity.y(), q.velocity.z(), std::cos(q.pose.z()), std::sin(q.pose.z()), q.released.value_or(q.velocity)};
  // Every rollout starts from the same pose, so its first clearance does not depend on the command.
  const float c0 = static_clearance(float(q.pose.x()), float(q.pose.y()), float(std::cos(q.pose.z())), float(std::sin(q.pose.z())));
  // Nobody has seen the floor there: as bad as an obstacle, except in the shadow of the robot itself. `hidden` holds, for the
  // surroundings, the number of unknown cells below and to the left of each cell; mostly it tells at once that there are none.
  const int reach = int(std::ceil((std::max({c.max_vx, -c.min_vx, c.max_vy}) * std::max(c.horizon, c.dynamic_horizon) + 2 * double(hull_r)) / g.cell));
  const int ax = ifloor((float(q.pose.x()) - ox) / cell) - reach, ay = ifloor((float(q.pose.y()) - oy) / cell) - reach, side = 2 * reach + 1;
  std::vector<int> hidden(size_t(side + 1) * size_t(side + 1), 0);
  for (int j = 0; j < side; ++j)
    for (int i = 0, row = 0; i < side; ++i) {
      const int gx = ax + i, gy = ay + j;
      const bool known = gx >= 0 && gy >= 0 && gx < g.w && gy < g.h && g.state[size_t(gy) * size_t(g.w) + size_t(gx)] != 0;
      row += !known && std::hypot((i - reach) * g.cell, (j - reach) * g.cell) > c.own_radius - 2 * g.cell;
      hidden[size_t(j + 1) * size_t(side + 1) + size_t(i + 1)] = hidden[size_t(j) * size_t(side + 1) + size_t(i + 1)] + row;
    }
  auto unseen = [&](const Motion& m) {
    const float hx = float(m.x + m.cs * double(hull_x)), hy = float(m.y + m.sn * double(hull_x));
    const int x0 = ifloor((hx - hull_r - ox) / cell) - ax, x1 = ifloor((hx + hull_r - ox) / cell) - ax + 1;
    const int y0 = ifloor((hy - hull_r - oy) / cell) - ay, y1 = ifloor((hy + hull_r - oy) / cell) - ay + 1;
    if (x0 >= 0 && y0 >= 0 && x1 <= side && y1 <= side) {
      auto at = [&](int x, int y) { return hidden[size_t(y) * size_t(side + 1) + size_t(x)]; };
      if (at(x1, y1) - at(x0, y1) - at(x1, y0) + at(x0, y0) == 0) return false;
    }
    for (const Disc& d : c.footprint) {
      const double px = m.x + m.cs * d.x - m.sn * d.y, py = m.y + m.sn * d.x + m.cs * d.y;
      if (std::hypot(px - q.pose.x(), py - q.pose.y()) < c.own_radius) continue;
      const int xi = ifloor(float((px - g.origin.x()) / g.cell)), yi = ifloor(float((py - g.origin.y()) / g.cell));
      if (xi < 0 || yi < 0 || xi >= g.w || yi >= g.h || g.state[size_t(yi) * size_t(g.w) + size_t(xi)] == 0) return true;
    }
    return false;
  };

  // When the robot has followed a command for the commit time, it knows better how everybody goes on. In every case it can then
  // choose what to do. What counts is how badly the best choice ends, on average over the cases.
  const int commit = std::clamp(int(std::lround(c.commit_time / c.dt)), 1, all_steps);
  const Pace one = pace(c.dt), two = pace(2 * c.dt);
  const std::array<std::array<double, 2>, 9> reactions = {{{0, 0}, {c.max_vx, 0}, {c.min_vx, 0}, {0, c.max_vy}, {0, -c.max_vy},
                                                           {c.max_vx, c.max_vy}, {c.max_vx, -c.max_vy}, {c.min_vx, c.max_vy}, {c.min_vx, -c.max_vy}}};
  std::vector<float> times;                // since now, after each of the double steps of a reaction
  for (int s = commit; s < all_steps; s += 2) times.push_back(float(std::min(s + 2, all_steps) * c.dt));
  std::vector<std::vector<float>> returning(people.size(), times);            // the same of everybody who turns round, in seconds of walking back
  for (size_t p = 0; p < people.size(); ++p)
    for (float& t : returning[p]) t = float(back(people[p], double(t)));
  std::vector<Outline> ways(reactions.size() * times.size());                 // of the robot, for each reaction,
  std::vector<float> beside(reactions.size() * people.size());                // and its smallest gap to where everybody is expected
  std::array<bool, 9> followed;                                               // which of them are worked out for the present command
  std::vector<uint8_t> favourite(cases.size(), 0);                            // reaction that was best for the command before
  auto along = [&](const Outline* way, const std::vector<float>& when, float x, float y, float vx, float vy) {
    float low[LANES];
    std::fill(low, low + LANES, 1e9f);
    for (size_t k = 0; k < when.size(); ++k) {
      const float px = x + vx * when[k], py = y + vy * when[k];
      for (int l = 0; l < LANES; ++l) {
        const float dx = way[k].x[l] - px, dy = way[k].y[l] - py, d2 = dx * dx + dy * dy;
        low[l] = d2 < low[l] ? d2 : low[l];
      }
    }
    return smallest(low);
  };
  // `closest` holds the gaps of all cases until the commit time and `early` how bad these are, `meets` tells in which cases the
  // command leads to contact if the robot never changes it. Gives up as soon as the result is `enough`.
  auto trapped = [&](const Motion& from, bool stuck, const uint8_t* meets, const float* closest, double early, double enough) {
    double sum = early;
    followed.fill(false);
    auto follow = [&](size_t r) {
      const auto [vx, vy] = reactions[r];
      const V3 aim = send(vx, vy, 0);
      const float need = float(c.margin + c.margin_speed * std::max(0.0, std::hypot(vx, vy) - c.min_speed));
      Motion m = from;
      bool stands = stuck;
      for (size_t k = 0; k < times.size(); ++k) {
        if (!stands) {
          const Motion n = advance(m, aim, two);
          const float cn = float(n.cs), sn = float(n.sn);
          stands = (sample(g.esdf, float(n.x) + cn * hull_x, float(n.y) + sn * hull_x, 0.f) < hull_r + need && static_clearance(float(n.x), float(n.y), cn, sn) < need) || unseen(n);
          if (!stands) m = n;
        }
        ways[r * times.size() + k] = outline(m.x, m.y, m.cs, m.sn);
      }
      for (size_t p = 0; people.size() > 1 && p < people.size(); ++p)
        beside[r * people.size() + p] = along(&ways[r * times.size()], times, people[p].x, people[p].y, people[p].vx, people[p].vy) - people[p].r;
      followed[r] = true;
    };
    for (size_t i = 0; i < cases.size(); ++i) {
      if (!meets[i]) continue;
      const float least = harm(closest[i]);                                   // is part of `early`
      const Person& o = people[i / CASES];
      const size_t first = favourite[i];
      float most = -kInf;                                                     // the largest gap that some reaction keeps
      for (size_t n = 0; n < reactions.size() && most < closest[i]; ++n) {
        const size_t r = n == 0 ? first : n <= first ? n - 1 : n;
        if (!followed[r]) follow(r);
        float near = std::min(closest[i], along(&ways[r * times.size()], (i + 1) % CASES ? times : returning[i / CASES], o.x, o.y, cases[i].vx, cases[i].vy) - o.r);
        // What helps against one person must not lead into another one.
        for (size_t p = 0; people.size() > 1 && p < people.size(); ++p)
          if (p != i / CASES) near = std::min(near, beside[r * people.size() + p]);
        if (near > most) most = near, favourite[i] = uint8_t(r);
      }
      sum += double(cases[i].w * (harm(most) - least));
      if (sum >= enough) break;
    }
    return sum;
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

  // Everything about a command except whether the robot could still get away afterwards, which takes longest to find out.
  struct Option {
    double bound;                 // its score if the robot could
    double vx, vy, wz, early, ttc, contact;
    float min_clear;
    bool stuck;
    Motion then;
    size_t poses, end;            // of its rollout, in `rolled`
  };
  std::vector<Option> options;
  std::vector<V3> traj, rolled;
  std::vector<uint8_t> meets;     // of all options, one entry per case: contact if it goes on like this,
  std::vector<float> gaps, closest(cases.size());      // and the smallest gap until the commit time
  struct Place {
    float x, y, vx, vy;           // of the middle of the footprint
  };
  std::vector<Place> at(people.empty() ? 0 : size_t(all_steps));              // where the robot is after each step of the present command,
  std::vector<Outline> outlines(at.size());
  std::vector<float> expected(at.size());                                     // its gap to where the next person is expected then,
  std::vector<uint8_t> met(cases.size());                                     // and the cases in which there is contact
  options.reserve(vxs.size() * vys.size() * wzs.size());
  rolled.reserve(options.capacity() * size_t(steps));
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
        const V3 aim = send(vx, vy, wz);
        Motion now = start, then = start;
        bool stuck = false;
        double early = 0;
        float min_clear = kInf;
        double ttc = c.horizon, contact = std::numeric_limits<double>::infinity(), clear_cost = 0, dyn_cost = 0, risk = 0;
        bool hit = false;
        for (int s = 0; s < all_steps && !(hit && people.empty()); ++s) {
          if (!hit) {
            const Motion next = advance(now, aim, one);
            if (s < steps) {
              const float cl = static_clearance(float(next.x), float(next.y), float(next.cs), float(next.sn));
              // From within an obstacle: away from it, after half a second in which the walk gets going.
              const float limit = !tight ? need : c0 > 0.f ? std::max(0.5f * c0, c0 - 0.01f) : std::min(need, c0 - 0.005f + 0.008f * float(std::max(0, s - 3)));
              min_clear = std::min(min_clear, cl);
              const double lack = std::clamp((c.comfortable - double(cl)) / c.comfortable, 0.0, 1.5);
              if (cl < limit || unseen(next)) {  // it will have to stop in front of this; for moving objects it stands here from now on
                hit = true;
                ttc = (s + 1) * c.dt;
                if (traj.empty()) traj.emplace_back(now.x, now.y, now.yaw);
                // Then it stays in the tight place. Otherwise a turn that touches at once would cost less than walking away.
                if (tight) clear_cost += lack * lack * (c.horizon - s * c.dt);
              } else {
                clear_cost += lack * lack * c.dt;
              }
            }
            if (!hit) {
              now = next;
              if (s < steps) traj.emplace_back(now.x, now.y, now.yaw);
            }
          }
          if (people.empty()) continue;
          at[size_t(s)] = {float(now.x + now.cs * double(hull_x)), float(now.y + now.sn * double(hull_x)), hit ? 0.f : float(now.cs * now.vx - now.sn * now.vy), hit ? 0.f : float(now.sn * now.vx + now.cs * now.vy)};
          outlines[size_t(s)] = outline(now.x, now.y, now.cs, now.sn);
          if (s + 1 == commit) then = now, stuck = hit;
        }
        if (!people.empty()) {
          std::fill(met.begin(), met.end(), 0);
          std::fill(closest.begin(), closest.end(), gap);
          std::fill(expected.begin(), expected.end(), kInf);
          for (size_t p = 0; p < people.size(); ++p) {
            const Person& o = people[p];
            for (int s = 0; s < all_steps; ++s) {
              const float t = float((s + 1) * c.dt), tb = float(back(o, double(t))), px = o.x + o.vx * t, py = o.y + o.vy * t;
              const Place& me = at[size_t(s)];
              const float d2 = (px - me.x) * (px - me.x) + (py - me.y) * (py - me.y), touch = hull_r + o.r + gap, any = touch + o.spread * t, close = hull_r + o.r + 0.6f;
              if (d2 < close * close) expected[size_t(s)] = std::min(expected[size_t(s)], gap_to(outlines[size_t(s)], px, py) - o.r);
              for (size_t i = d2 > any * any ? (p + 1) * CASES - 1 : p * CASES; i < (p + 1) * CASES; ++i) {
                if ((met[i] && s >= commit) || cases[i].w <= 0.f) continue;
                const float ti = (i + 1) % CASES ? t : tb, mx = o.x + cases[i].vx * ti, my = o.y + cases[i].vy * ti, ex = mx - me.x, ey = my - me.y, e2 = ex * ex + ey * ey;
                if (e2 > touch * touch) continue;
                const float near = gap_to(outlines[size_t(s)], mx, my) - o.r;
                if (s < commit) closest[i] = std::min(closest[i], near);
                if (near < gap && !met[i]) {
                  // Sooner is worse, because later there is still time to decide otherwise. Walking into somebody is worse than being
                  // run into.
                  const float towards = (me.vx * ex + me.vy * ey) / std::max(0.1f, std::sqrt(e2));
                  met[i] = 1, risk += double(cases[i].w * (0.6f + 0.4f * std::clamp(towards / 0.3f, 0.f, 1.f))) * std::clamp(1.0 - (double(t) - 1.5) / 3.6, 0.25, 1.0);
                }
              }
            }
          }
          for (size_t i = 0; escape && i < cases.size(); ++i) early += double(cases[i].w * harm(closest[i]));
          for (int s = 0; s < all_steps; ++s) {
            const double lack = std::clamp((0.6 - double(expected[size_t(s)])) / 0.6, 0.0, 1.0);
            dyn_cost += lack * lack * c.dt;
            if (expected[size_t(s)] < 0.f) contact = std::min(contact, (s + 1) * c.dt);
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
        if (escape) {
          score += c.w_haste * std::max(0.0, vx - q.speed_limit) + c.w_trapped * early + reluctance * V3(vx - last.x(), vy - last.y(), 0.3 * (wz - last.z())).norm();
        }
        if (c.explain)
          best.table.push_back({float(vx), float(vy), float(wz), float(score), float(goal_cost), float(heading), float(clear_cost / c.horizon * 2.0), float(miss), min_clear, float(risk), float(dyn_cost / c.dynamic_horizon * 2.0), -1.f});
        options.push_back({score, vx, vy, wz, early, ttc, contact, min_clear, stuck, then, rolled.size(), rolled.size() + traj.size()});
        rolled.insert(rolled.end(), traj.begin(), traj.end());
        if (escape) meets.insert(meets.end(), met.begin(), met.end()), gaps.insert(gaps.end(), closest.begin(), closest.end());
      }

  // The best command is found without working out the rest: no command can be better than its bound.
  std::vector<uint32_t> heap(options.size());
  std::iota(heap.begin(), heap.end(), 0u);
  const auto later = [&](uint32_t a, uint32_t b) { return options[a].bound != options[b].bound ? options[a].bound > options[b].bound : a > b; };
  std::make_heap(heap.begin(), heap.end(), later);
  double best_score = 1e18;
  while (!heap.empty()) {
    std::pop_heap(heap.begin(), heap.end(), later);
    const uint32_t k = heap.back();
    heap.pop_back();
    const Option& o = options[k];
    if (o.bound >= best_score && !c.explain) break;
    double score = o.bound;
    if (escape) {
      const double enough = c.explain ? 1e18 : o.early + (best_score - o.bound) / c.w_trapped;
      const double caught = trapped(o.then, o.stuck, &meets[size_t(k) * cases.size()], &gaps[size_t(k) * cases.size()], o.early, enough);
      score += c.w_trapped * (caught - o.early);
      if (c.explain) best.table[k][3] = float(score), best.table[k][11] = float(caught);
    }
    if (score >= best_score) continue;
    best_score = best.score = score;
    best.feasible = true;
    best.command = V3(o.vx, o.vy, o.wz);
    best.clearance = double(o.min_clear), best.time_to_collision = o.ttc, best.time_to_contact = o.contact;
    best.trajectory.assign(rolled.begin() + std::ptrdiff_t(o.poses), rolled.begin() + std::ptrdiff_t(o.end));
  }
  best.ms = ms_since(t0);
  return best;
}

}  // namespace g1rt
