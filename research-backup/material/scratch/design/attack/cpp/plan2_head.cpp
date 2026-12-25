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

