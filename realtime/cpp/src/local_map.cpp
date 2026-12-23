#include "g1rt/local_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "g1rt/edt.hpp"

namespace g1rt {
namespace {
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }
constexpr float kNever = -1e9f;
}  // namespace

LocalMap::LocalMap(const LocalMapConfig& c) : cfg_(c), inv_(float(1.0 / c.cell)) {
  const size_t n = size_t(c.nx) * size_t(c.ny) * size_t(c.nz), m = size_t(c.nx) * size_t(c.ny);
  odds_.assign(n, 0.f);
  zmean_.assign(n, 0.f);
  count_.assign(n, 0);
  last_hit_.assign(n, kNever);
  recent_.assign(n, 0);
  hit_scan_.assign(n, 0);
  miss_scan_.assign(n, 0);
  miss_count_.assign(n, 0);
  assumed_.assign(m, 0);
  assumed_z_.assign(m, 0.f);
  state_.assign(m, kUnknown);
  ground_.assign(m, std::numeric_limits<float>::quiet_NaN());
  esdf_.assign(m, std::numeric_limits<float>::infinity());
  unk_.assign(m, 0.f);
}

void LocalMap::clear_voxel(size_t i) {
  odds_[i] = 0.f;
  zmean_[i] = 0.f;
  count_[i] = 0;
  last_hit_[i] = kNever;
  recent_[i] = 0;
}

void LocalMap::recenter(const V3& foot) {
  const int nbx = ifloor(foot.x() * inv_) - cfg_.nx / 2, nby = ifloor(foot.y() * inv_) - cfg_.ny / 2;
  // The vertical window only follows real height changes, otherwise walking would shift it constantly.
  int nbz = ifloor((foot.z() - cfg_.z_below) * inv_);
  if (placed_ && std::abs(nbz - bz_) < 4) nbz = bz_;
  if (!placed_) {
    bx_ = nbx, by_ = nby, bz_ = nbz;
    placed_ = true;
    return;
  }
  auto wipe_column = [&](int x, int y) {
    for (int z = 0; z < cfg_.nz; ++z) clear_voxel(index(x, y, z));
    const auto m = [](int a, int n) { return a >= 0 ? a % n : (n - 1 - ((-a - 1) % n)); };
    assumed_[size_t(m(x, cfg_.nx)) * size_t(cfg_.ny) + size_t(m(y, cfg_.ny))] = 0;
  };
  for (int x = nbx; x < nbx + cfg_.nx; ++x) {
    const bool new_x = x < bx_ || x >= bx_ + cfg_.nx;
    if (!new_x && nby == by_) continue;
    for (int y = nby; y < nby + cfg_.ny; ++y)
      if (new_x || y < by_ || y >= by_ + cfg_.ny) wipe_column(x, y);
  }
  if (nbz != bz_)
    for (int z = nbz; z < nbz + cfg_.nz; ++z)
      if (z < bz_ || z >= bz_ + cfg_.nz)
        for (int x = nbx; x < nbx + cfg_.nx; ++x)
          for (int y = nby; y < nby + cfg_.ny; ++y) clear_voxel(index(x, y, z));
  bx_ = nbx, by_ = nby, bz_ = nbz;
}

void LocalMap::assume_free(double x, double y, double radius, double z) {
  const int r = int(std::ceil(radius * inv_));
  const int cx = ifloor(x * inv_), cy = ifloor(y * inv_);
  if (!placed_) recenter(V3(x, y, z));
  auto m = [](int a, int n) { return a >= 0 ? a % n : (n - 1 - ((-a - 1) % n)); };
  for (int i = cx - r; i <= cx + r; ++i)
    for (int j = cy - r; j <= cy + r; ++j) {
      if (i < bx_ || i >= bx_ + cfg_.nx || j < by_ || j >= by_ + cfg_.ny) continue;
      const double dx = (i + 0.5) * cfg_.cell - x, dy = (j + 0.5) * cfg_.cell - y;
      if (dx * dx + dy * dy > radius * radius) continue;
      const size_t k = size_t(m(i, cfg_.nx)) * size_t(cfg_.ny) + size_t(m(j, cfg_.ny));
      assumed_[k] = 1;
      assumed_z_[k] = float(z);
    }
}

void LocalMap::seed(const float* xyz, size_t n) {
  for (size_t i = 0; i < n; ++i, xyz += 3) {
    const int x = ifloor(xyz[0] * inv_), y = ifloor(xyz[1] * inv_), z = ifloor(xyz[2] * inv_);
    if (!placed_ || !inside(x, y, z)) continue;
    const size_t k = index(x, y, z);
    if (count_[k]) continue;  // live data wins
    odds_[k] = std::max(odds_[k], cfg_.occupied + 0.5f);
    zmean_[k] = xyz[2] - float(z) * float(cfg_.cell);
    count_[k] = 1;
  }
}

LocalMapStats LocalMap::update(double t, const float* xyz, size_t n, const V3& origin, const V3& foot) {
  LocalMapStats st;
  const auto start = Clock::now();
  if (t_ref_ < 0) t_ref_ = t;
  const float now = float(t - t_ref_), cell = float(cfg_.cell);
  ++scan_;
  recenter(foot);
  st.points = int(n);

  // Returns first: a voxel that is hit in this scan is never cleared by the same scan.
  dyn_index_.clear();
  touched_.clear();
  static thread_local std::vector<int32_t> hits;
  hits.assign(n, -1);
  for (size_t i = 0; i < n; ++i) {
    const float* q = xyz + 3 * i;
    const int x = ifloor(q[0] * inv_), y = ifloor(q[1] * inv_), z = ifloor(q[2] * inv_);
    if (!inside(x, y, z)) continue;
    const size_t k = index(x, y, z);
    hits[i] = int32_t(k);
    hit_scan_[k] = scan_;
  }

  // Free space along the rays, with an integer grid walk.
  auto mark = Clock::now();
  const V3f o = origin.cast<float>();
  const int ox = ifloor(o.x() * inv_), oy = ifloor(o.y() * inv_), oz = ifloor(o.z() * inv_);
  if (inside(ox, oy, oz)) {
    const float rmax = float(cfg_.max_clear_range), margin = float(cfg_.end_margin);
    for (size_t i = 0; i < n; i += size_t(std::max(1, cfg_.ray_stride))) {
      const V3f e(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
      const V3f d = e - o;
      const float len = d.norm();
      const float reach = std::min(len - margin, rmax);
      if (!(reach > cell)) continue;
      const V3f u = d / len;
      int c[3] = {ox, oy, oz}, step[3];
      float tm[3], td[3];
      for (int k = 0; k < 3; ++k) {
        if (std::fabs(u[k]) < 1e-9f) {
          step[k] = 0;
          tm[k] = td[k] = std::numeric_limits<float>::infinity();
        } else {
          step[k] = u[k] > 0 ? 1 : -1;
          const float edge = float(c[k] + (u[k] > 0 ? 1 : 0)) * cell;
          tm[k] = (edge - o[k]) / u[k];
          td[k] = cell / std::fabs(u[k]);
        }
      }
      float s = 0;
      while (s < reach) {
        const size_t k = index(c[0], c[1], c[2]);
        if (hit_scan_[k] != scan_) {
          if (miss_scan_[k] != scan_) {
            miss_scan_[k] = scan_;
            miss_count_[k] = 1;
            touched_.push_back(k);
          } else if (miss_count_[k] < 60000) {
            ++miss_count_[k];
          }
        }
        const int a = tm[0] < tm[1] ? (tm[0] < tm[2] ? 0 : 2) : (tm[1] < tm[2] ? 1 : 2);
        s = tm[a];
        tm[a] += td[a];
        c[a] += step[a];
        if (!inside(c[0], c[1], c[2])) break;
      }
    }
  }
  st.ms_rays = ms_since(mark);

  // Moving-object seeds are judged against the evidence from earlier scans.
  mark = Clock::now();
  const int nb[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0) continue;
    const size_t k = size_t(hits[i]);
    if (odds_[k] > cfg_.confident_free) continue;
    const float* q = xyz + 3 * i;
    const int x = ifloor(q[0] * inv_), y = ifloor(q[1] * inv_), z = ifloor(q[2] * inv_);
    bool clean = true;
    for (const auto& b : nb) {
      if (!inside(x + b[0], y + b[1], z + b[2])) continue;
      if (odds_[index(x + b[0], y + b[1], z + b[2])] > 0.f) {
        clean = false;
        break;
      }
    }
    if (clean) dyn_index_.push_back(int32_t(i));
  }
  st.dynamic_points = int(dyn_index_.size());

  for (size_t k : touched_) {
    const float before = odds_[k];
    // A single ray that grazes a voxel is weak evidence; several rays through it are not.
    const float w = miss_count_[k] >= 3 ? 1.f : 0.5f;
    odds_[k] = std::max(cfg_.lo, before + w * cfg_.miss);
    if (before >= cfg_.occupied && odds_[k] < 0.f) ++st.cleared;
    if (count_[k] && odds_[k] < 0.f) {
      count_[k] = 0;
      zmean_[k] = 0.f;
      recent_[k] = 0;
      last_hit_[k] = kNever;
      // Torus index -> world index.
      const int zi = int(k % size_t(cfg_.nz)), yi = int((k / size_t(cfg_.nz)) % size_t(cfg_.ny)),
                xi = int(k / (size_t(cfg_.nz) * size_t(cfg_.ny)));
      auto unwrap = [](int a, int base, int m) {
        const int r = ((base % m) + m) % m;
        return base + ((a - r) % m + m) % m;
      };
      cleared_.push_back(unwrap(xi, bx_, cfg_.nx));
      cleared_.push_back(unwrap(yi, by_, cfg_.ny));
      cleared_.push_back(unwrap(zi, bz_, cfg_.nz));
    }
  }
  st.voxels_touched = int(touched_.size());

  touched_.clear();
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0) continue;
    const size_t k = size_t(hits[i]);
    const float* q = xyz + 3 * i;
    const float z = q[2] - std::floor(q[2] * inv_) * cell;
    const int c = std::min<int>(count_[k], 50);
    zmean_[k] += (z - zmean_[k]) / float(c + 1);
    if (count_[k] < 255) ++count_[k];
    if (now - last_hit_[k] > float(cfg_.obstacle_hold)) recent_[k] = 0;
    if (recent_[k] < 255) ++recent_[k];
    if (last_hit_[k] != now) {  // evidence counts once per scan
      odds_[k] = std::min(cfg_.hi, odds_[k] + (odds_[k] < cfg_.confident_free * 0.5f ? cfg_.hit_in_free : cfg_.hit));
      last_hit_[k] = now;
    }
  }
  st.ms_update = ms_since(mark);

  mark = Clock::now();
  analyse_ground(t, foot);
  st.ms_ground = ms_since(mark);
  mark = Clock::now();
  distances();
  st.ms_esdf = ms_since(mark);
  mark = Clock::now();
  track(t, xyz);
  st.tracks = int(tracks_.size());
  st.ms_tracks = ms_since(mark);
  st.ms_total = ms_since(start);
  return st;
}

// Region growing from the feet. Ground is whatever continuous surface the robot can step onto, so
// ramps work, table tops and ceilings are never mistaken for ground, and a hole shows up as a border.
void LocalMap::analyse_ground(double t, const V3& foot) {
  const int w = cfg_.nx, h = cfg_.ny;
  const float cell = float(cfg_.cell), now = float(t - t_ref_);
  std::fill(state_.begin(), state_.end(), uint8_t(kUnknown));
  std::fill(ground_.begin(), ground_.end(), std::numeric_limits<float>::quiet_NaN());
  auto m = [](int a, int n) { return a >= 0 ? a % n : (n - 1 - ((-a - 1) % n)); };
  auto solid = [&](size_t k) {
    if (odds_[k] >= cfg_.occupied && count_[k]) return true;
    return recent_[k] >= cfg_.min_recent_hits && now - last_hit_[k] <= float(cfg_.obstacle_hold);
  };
  // Decides the state of one column given the height of the ground it is entered from.
  auto classify = [&](int gx, int gy, float from, float& height) -> uint8_t {
    const int x = bx_ + gx, y = by_ + gy;
    const float up = float(cfg_.step_height), down = float(cfg_.drop_height);
    float best = std::numeric_limits<float>::quiet_NaN(), below = -std::numeric_limits<float>::infinity();
    const int z0 = std::max(bz_, ifloor((from - 0.9f) * inv_)), z1 = std::min(bz_ + cfg_.nz - 1, ifloor((from + up + cell) * inv_));
    for (int z = z1; z >= z0; --z) {
      const size_t k = index(x, y, z);
      if (!solid(k)) continue;
      const float s = float(z) * cell + zmean_[k];
      if (s > from + up) continue;
      if (s >= from - down) {
        if (!(std::fabs(best - from) <= std::fabs(s - from))) best = s;
      } else if (s > below) {
        below = s;
      }
    }
    if (!std::isfinite(best)) {
      const size_t a = size_t(m(x, w)) * size_t(h) + size_t(m(y, h));
      if (assumed_[a] && std::fabs(assumed_z_[a] - from) < 0.25f) best = assumed_z_[a];
    }
    const float base = std::isfinite(best) ? best : from;
    height = base;
    const int c0 = std::max(bz_, ifloor((base + up) * inv_)), c1 = std::min(bz_ + cfg_.nz - 1, ifloor((base + float(cfg_.robot_height)) * inv_));
    for (int z = c0; z <= c1; ++z) {
      const size_t k = index(x, y, z);
      if (!solid(k)) continue;
      const float s = float(z) * cell + zmean_[k];
      if (s > base + up && s < base + float(cfg_.robot_height)) return kObstacle;
    }
    if (std::isfinite(best)) return kFree;
    return std::isfinite(below) ? kDrop : kUnknown;
  };

  queue_.clear();
  const int fx = ifloor(foot.x() * inv_) - bx_, fy = ifloor(foot.y() * inv_) - by_;
  const int r0 = std::max(1, int(0.25f * inv_));
  for (int dx = -r0; dx <= r0; ++dx)
    for (int dy = -r0; dy <= r0; ++dy) {
      const int gx = fx + dx, gy = fy + dy;
      if (gx < 0 || gy < 0 || gx >= w || gy >= h) continue;
      float z;
      const uint8_t s = classify(gx, gy, float(foot.z()), z);
      const size_t i = size_t(gy) * size_t(w) + size_t(gx);
      if (s == kFree || (s == kUnknown && dx * dx + dy * dy <= r0 * r0)) {  // the robot is standing here
        state_[i] = kFree;
        ground_[i] = s == kFree ? z : float(foot.z());
        queue_.push_back(int(i));
      }
    }
  for (size_t head = 0; head < queue_.size(); ++head) {
    const int i = queue_[head], gx = i % w, gy = i / w;
    const float from = ground_[size_t(i)];
    static constexpr int D[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& d : D) {
      const int x = gx + d[0], y = gy + d[1];
      if (x < 0 || y < 0 || x >= w || y >= h) continue;
      const size_t j = size_t(y) * size_t(w) + size_t(x);
      if (state_[j] == kFree) continue;
      float z;
      const uint8_t s = classify(x, y, from, z);
      if (s == kFree) {
        state_[j] = kFree;
        ground_[j] = z;
        queue_.push_back(int(j));
      } else if (state_[j] == kUnknown || (state_[j] == kDrop && s == kObstacle)) {
        state_[j] = s;
        if (s != kUnknown) ground_[j] = z;
      }
    }
  }
  // Slope over a 5-cell baseline; single-cell noise must not count as slope.
  for (int y = 2; y + 2 < h; ++y)
    for (int x = 2; x + 2 < w; ++x) {
      const size_t i = size_t(y) * size_t(w) + size_t(x);
      if (state_[i] != kFree) continue;
      auto avg = [&](int ax, int ay, int bx, int by) {  // mean of three cells along a side
        float s = 0;
        int c = 0;
        for (int k = -1; k <= 1; ++k) {
          const size_t j = size_t(y + ay + k * by) * size_t(w) + size_t(x + ax + k * bx);
          if (state_[j] == kFree) s += ground_[j], ++c;
        }
        return c >= 2 ? s / float(c) : std::numeric_limits<float>::quiet_NaN();
      };
      const float dx = (avg(2, 0, 0, 1) - avg(-2, 0, 0, 1)) / (4 * cell), dy = (avg(0, 2, 1, 0) - avg(0, -2, 1, 0)) / (4 * cell);
      const float g = std::sqrt((std::isfinite(dx) ? dx * dx : 0.f) + (std::isfinite(dy) ? dy * dy : 0.f));
      if (g > float(cfg_.max_slope)) state_[i] = kDrop;
    }
}

void LocalMap::distances() {
  const int w = cfg_.nx, h = cfg_.ny;
  static thread_local std::vector<uint8_t> mask;
  mask.resize(state_.size());
  for (size_t i = 0; i < state_.size(); ++i) mask[i] = state_[i] == kObstacle || state_[i] == kDrop;
  distance_transform(mask.data(), w, h, esdf_);
  for (size_t i = 0; i < state_.size(); ++i) mask[i] = state_[i] == kUnknown;
  distance_transform(mask.data(), w, h, unk_);
  const float c = float(cfg_.cell);
  // Distance between cell centres minus half a cell approximates the distance to the obstacle surface.
  for (float& v : esdf_) v = std::max(0.f, v * c - 0.5f * c);
  for (float& v : unk_) v = std::max(0.f, v * c - 0.5f * c);
}

void LocalMap::track(double t, const float* xyz) {
  // Clusters of moving returns on a coarse 2D grid.
  struct Cluster {
    Eigen::Vector2d sum = Eigen::Vector2d::Zero(), lo = Eigen::Vector2d::Constant(1e9), hi = Eigen::Vector2d::Constant(-1e9);
    double z0 = 1e9, z1 = -1e9;
    int n = 0;
  };
  std::vector<Cluster> clusters;
  if (!dyn_index_.empty()) {
    const float g = float(cfg_.cluster_gap);
    std::vector<std::pair<uint64_t, int32_t>> cells;
    cells.reserve(dyn_index_.size());
    for (int32_t i : dyn_index_) cells.emplace_back(pack_key(ifloor(xyz[3 * i] / g), ifloor(xyz[3 * i + 1] / g), 0), i);
    std::sort(cells.begin(), cells.end());
    std::vector<uint64_t> key;
    std::vector<std::pair<size_t, size_t>> span;
    for (size_t i = 0; i < cells.size();) {
      size_t j = i;
      while (j < cells.size() && cells[j].first == cells[i].first) ++j;
      key.push_back(cells[i].first);
      span.emplace_back(i, j);
      i = j;
    }
    std::vector<int> label(key.size(), -1), stack;
    for (size_t s = 0; s < key.size(); ++s) {
      if (label[s] >= 0) continue;
      const int id = int(clusters.size());
      clusters.emplace_back();
      label[s] = id;
      stack.push_back(int(s));
      while (!stack.empty()) {
        const size_t a = size_t(stack.back());
        stack.pop_back();
        Cluster& c = clusters.back();
        for (size_t i = span[a].first; i < span[a].second; ++i) {
          const float* q = xyz + 3 * cells[i].second;
          const Eigen::Vector2d p(q[0], q[1]);
          c.sum += p;
          c.lo = c.lo.cwiseMin(p);
          c.hi = c.hi.cwiseMax(p);
          c.z0 = std::min(c.z0, double(q[2]));
          c.z1 = std::max(c.z1, double(q[2]));
          ++c.n;
        }
        int x, y, z;
        unpack_key(key[a], x, y, z);
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy) {
            const auto it = std::lower_bound(key.begin(), key.end(), pack_key(x + dx, y + dy, 0));
            if (it == key.end() || *it != pack_key(x + dx, y + dy, 0)) continue;
            const size_t b = size_t(it - key.begin());
            if (label[b] < 0) {
              label[b] = id;
              stack.push_back(int(b));
            }
          }
      }
    }
  }

  // Constant-velocity Kalman filter per object.
  auto predict = [&](const Track& k, double dt, Eigen::Vector4d& x, Eigen::Matrix4d& P) {
    x << k.p + k.v * dt, k.v;
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = F(1, 3) = dt;
    const double q = 1.5 * 1.5;  // people change their velocity by about 1.5 m/s within a second
    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    for (int a = 0; a < 2; ++a) {
      Q(a, a) = q * dt * dt * dt / 3;
      Q(a, a + 2) = Q(a + 2, a) = q * dt * dt / 2;
      Q(a + 2, a + 2) = q * dt;
    }
    P = F * k.P * F.transpose() + Q;
  };
  std::vector<uint8_t> used(clusters.size(), 0);
  for (Track& k : tracks_) {
    Eigen::Vector4d x;
    Eigen::Matrix4d P;
    predict(k, t - k.t, x, P);
    int best = -1;
    double bd = cfg_.association_gate;
    for (size_t c = 0; c < clusters.size(); ++c) {
      if (used[c] || clusters[c].n < cfg_.min_cluster_points / 2) continue;
      const double d = (0.5 * (clusters[c].lo + clusters[c].hi) - x.head<2>()).norm();
      if (d < bd) bd = d, best = int(c);
    }
    if (best < 0) continue;
    used[size_t(best)] = 1;
    const Cluster& c = clusters[size_t(best)];
    const Eigen::Vector2d z = 0.5 * (c.lo + c.hi);
    const double r2 = 0.10 * 0.10;  // the visible side of a person moves the centre by about 10 cm
    const Eigen::Matrix2d S = P.topLeftCorner<2, 2>() + Eigen::Matrix2d::Identity() * r2;
    const Eigen::Matrix<double, 4, 2> K = P.leftCols<2>() * S.inverse();
    x += K * (z - x.head<2>());
    P -= K * P.topRows<2>();
    k.p = x.head<2>();
    k.v = x.tail<2>();
    k.P = 0.5 * (P + P.transpose());
    k.t = t;
    ++k.hits;
    const double rad = std::clamp(0.5 * (c.hi - c.lo).norm() * 0.75, 0.2, 0.9);
    k.radius += 0.2 * (rad - k.radius);
    k.z_min = c.z0, k.z_max = c.z1;
  }
  for (size_t i = 0; i < clusters.size(); ++i) {
    const Cluster& c = clusters[i];
    if (used[i] || c.n < cfg_.min_cluster_points || c.z1 - c.z0 < cfg_.min_object_height ||
        (c.hi - c.lo).maxCoeff() > cfg_.max_object_size)
      continue;
    Track k;
    k.id = next_id_++;
    k.t = k.first_seen = t;
    k.p = 0.5 * (c.lo + c.hi);
    k.v.setZero();
    k.P.setZero();
    k.P.topLeftCorner<2, 2>() = Eigen::Matrix2d::Identity() * 0.02;
    k.P.bottomRightCorner<2, 2>() = Eigen::Matrix2d::Identity() * 1.0;
    k.radius = std::clamp(0.5 * (c.hi - c.lo).norm() * 0.75, 0.2, 0.9);
    k.z_min = c.z0, k.z_max = c.z1;
    k.hits = 1;
    tracks_.push_back(k);
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& k) {
                                 return t - k.t > (k.hits >= cfg_.confirm_hits ? cfg_.track_timeout : 0.25);
                               }),
                tracks_.end());
}

std::vector<int32_t> LocalMap::take_cleared() {
  std::vector<int32_t> out;
  out.swap(cleared_);
  return out;
}

std::vector<float> LocalMap::occupied_voxels() const {
  std::vector<float> out;
  const float c = float(cfg_.cell);
  for (int x = bx_; x < bx_ + cfg_.nx; ++x)
    for (int y = by_; y < by_ + cfg_.ny; ++y)
      for (int z = bz_; z < bz_ + cfg_.nz; ++z) {
        const size_t k = index(x, y, z);
        if (odds_[k] < cfg_.occupied || !count_[k]) continue;
        out.insert(out.end(), {(float(x) + 0.5f) * c, (float(y) + 0.5f) * c, float(z) * c + zmean_[k], odds_[k]});
      }
  return out;
}

}  // namespace g1rt
