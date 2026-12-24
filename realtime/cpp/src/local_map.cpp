#include "g1rt/local_map.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "g1rt/edt.hpp"

namespace g1rt {
namespace {
constexpr float kSole = 0.05f;  // returns on people start this high above the floor [m]
constexpr float kInf = std::numeric_limits<float>::infinity();
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }
constexpr float kNever = -1e9f;
constexpr float kReturn = 16.f;  // one return in units of recent_
}  // namespace

LocalMap::LocalMap(const LocalMapConfig& c) : cfg_(c), inv_(float(1.0 / c.cell)) {
  auto log2_exact = [](int n) {
    int b = 0;
    while ((1 << b) < n) ++b;
    if (n < 16 || (1 << b) != n) throw std::invalid_argument("nx and ny of the local map must be powers of two");
    return b;
  };
  log2_exact(c.nx);
  sy_ = log2_exact(c.ny);
  if (c.nz != kLevels) throw std::invalid_argument("nz of the local map must be 64, one bit per level");
  const size_t m = size_t(c.nx) * size_t(c.ny), n = m * kLevels;
  odds_.assign(n, 0.f);
  zmean_.assign(n, 0.f);
  last_hit_.assign(n, kNever);
  count_.assign(n, 0);
  recent_.assign(n, 0);
  for (auto* v : {&occupied_, &fresh_, &known_, &empty_, &near_, &hit_, &ray1_, &ray2_, &near_hit_, &near_ray_, &through_[0], &through_[1], &through_[2]})
    v->assign(m, 0);
  assumed_.assign(m, 0);
  assumed_z_.assign(m, 0.f);
  state_.assign(m, kUnknown);
  ground_.assign(m, std::numeric_limits<float>::quiet_NaN());
  esdf_.assign(m, std::numeric_limits<float>::infinity());
}

void LocalMap::clear_levels(size_t q, uint64_t bits) {
  for (uint64_t r = bits; r; r &= r - 1) {
    const size_t k = q * kLevels + size_t(__builtin_ctzll(r));
    odds_[k] = 0.f;
    zmean_[k] = 0.f;
    count_[k] = 0;
    last_hit_[k] = kNever;
    recent_[k] = 0;
  }
  for (auto* v : {&occupied_, &fresh_, &known_, &empty_, &near_, &through_[0], &through_[1], &through_[2]}) (*v)[q] &= ~bits;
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
  for (int x = nbx; x < nbx + cfg_.nx; ++x) {
    const bool new_x = x < bx_ || x >= bx_ + cfg_.nx;
    if (!new_x && nby == by_) continue;
    for (int y = nby; y < nby + cfg_.ny; ++y)
      if (new_x || y < by_ || y >= by_ + cfg_.ny) {
        const size_t q = column(x, y);
        clear_levels(q, ~0ull);
        assumed_[q] = 0;
      }
  }
  if (nbz != bz_) {
    uint64_t gone = 0;
    for (int z = nbz; z < nbz + kLevels; ++z)
      if (z < bz_ || z >= bz_ + kLevels) gone |= level_bit(z);
    for (size_t q = 0; q < occupied_.size(); ++q) clear_levels(q, gone);
  }
  bx_ = nbx, by_ = nby, bz_ = nbz;
}

void LocalMap::assume_free(double x, double y, double radius, double z) {
  const int r = int(std::ceil(radius * inv_));
  const int cx = ifloor(x * inv_), cy = ifloor(y * inv_);
  if (!placed_) recenter(V3(x, y, z));
  for (int i = cx - r; i <= cx + r; ++i)
    for (int j = cy - r; j <= cy + r; ++j) {
      if (i < bx_ || i >= bx_ + cfg_.nx || j < by_ || j >= by_ + cfg_.ny) continue;
      const double dx = (i + 0.5) * cfg_.cell - x, dy = (j + 0.5) * cfg_.cell - y;
      if (dx * dx + dy * dy > radius * radius) continue;
      const size_t k = column(i, j);
      assumed_[k] = 1;
      assumed_z_[k] = float(z);
    }
}

void LocalMap::seed(const float* xyz, size_t n) {
  for (size_t i = 0; i < n; ++i, xyz += 3) {
    const int x = ifloor(xyz[0] * inv_), y = ifloor(xyz[1] * inv_), z = ifloor(xyz[2] * inv_);
    if (!placed_ || !inside(x, y, z)) continue;
    const size_t q = column(x, y), k = q * kLevels + level(z);
    if (count_[k]) continue;  // live data wins
    odds_[k] = std::max(odds_[k], cfg_.occupied + 0.5f);
    zmean_[k] = xyz[2] - float(z) * float(cfg_.cell);
    count_[k] = 1;
    recent_[k] = uint16_t(cfg_.min_recent_hits * int(kReturn));
    known_[q] |= level_bit(z), occupied_[q] |= level_bit(z), empty_[q] &= ~level_bit(z);
  }
}

template <class F>
void LocalMap::walk(const V3f& o, const V3f& p, float margin, float limit, F&& visit) const {
  const float cell = float(cfg_.cell);
  const int lo[3] = {bx_, by_, bz_}, hi[3] = {bx_ + cfg_.nx - 1, by_ + cfg_.ny - 1, bz_ + kLevels - 1};
  const V3f d = p - o;
  const float len = d.norm();
  float reach = std::min(len - margin, limit);
  if (!(reach > cell)) return;
  const V3f u = d / len;
  // Clip the far end to the window, which is convex and contains the sensor.
  for (int k = 0; k < 3; ++k) {
    if (std::fabs(u[k]) < 1e-9f) continue;
    const float bound = u[k] > 0 ? float(hi[k] + 1) * cell : float(lo[k]) * cell;
    reach = std::min(reach, (bound - o[k]) / u[k] - 1e-3f);
  }
  if (!(reach > cell)) return;
  const V3f e = o + u * reach;
  int c[3], step[3];
  float tm[3], td[3];
  for (int k = 0; k < 3; ++k) {
    c[k] = std::clamp(ifloor(e[k] * inv_), lo[k], hi[k]);
    if (std::fabs(u[k]) < 1e-9f) {
      step[k] = 0;
      tm[k] = td[k] = kInf;
    } else {  // direction -u
      step[k] = u[k] > 0 ? -1 : 1;
      const float edge = float(c[k] + (u[k] > 0 ? 0 : 1)) * cell;
      tm[k] = (e[k] - edge) / u[k];
      td[k] = cell / std::fabs(u[k]);
    }
  }
  for (float s = 0; s < reach;) {
    if (!visit(column(c[0], c[1]), level_bit(c[2]))) return;
    const int a = tm[0] < tm[1] ? (tm[0] < tm[2] ? 0 : 2) : (tm[1] < tm[2] ? 1 : 2);
    s = tm[a];
    tm[a] += td[a];
    c[a] += step[a];
    if (c[a] < lo[a] || c[a] > hi[a]) return;
  }
}

LocalMapStats LocalMap::update(double t, const float* xyz, size_t n, const V3& origin, const V3& foot, const float* near, size_t n_near,
                               const V3& lens) {
  LocalMapStats st;
  const auto start = Clock::now();
  if (t_ref_ < 0) t_ref_ = t;
  const float now = float(t - t_ref_), cell = float(cfg_.cell);
  ++scan_;
  recenter(foot);
  st.points = int(n);

  // Returns first: a voxel that is hit in this scan is never cleared by the same scan.
  std::fill(hit_.begin(), hit_.end(), 0);
  std::fill(ray1_.begin(), ray1_.end(), 0);
  std::fill(ray2_.begin(), ray2_.end(), 0);
  static thread_local std::vector<int32_t> hits;
  hits.assign(n, -1);
  for (size_t i = 0; i < n; ++i) {
    const float* p = xyz + 3 * i;
    const int x = ifloor(p[0] * inv_), y = ifloor(p[1] * inv_), z = ifloor(p[2] * inv_);
    if (!inside(x, y, z)) continue;
    const size_t q = column(x, y);
    hits[i] = int32_t(q * kLevels + level(z));
    hit_[q] |= level_bit(z);
  }

  // Free space along the rays, walked from the return towards the sensor. Rays converge at the sensor, so
  // once a ray runs through voxels that enough other rays of this scan have already crossed, the rest of
  // its way has been covered too and the walk can stop. Crossings are counted in two bit planes (0..3).
  auto mark = Clock::now();
  const V3f o = origin.cast<float>();
  if (inside(ifloor(o.x() * inv_), ifloor(o.y() * inv_), ifloor(o.z() * inv_))) {
    const float rmax = float(cfg_.max_clear_range), margin = float(cfg_.end_margin), far = std::min(float(cfg_.dense_clear_range), rmax);
    for (size_t i = 0; i < n; ++i) {
      int covered = 0;
      walk(o, V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]), margin, i % size_t(cfg_.far_stride) ? far : rmax, [&](size_t q, uint64_t bit) {
        if (hit_[q] & bit) return true;
        const uint64_t a = ray1_[q] & bit, b = ray2_[q] & bit;
        if (a && b) return ++covered < cfg_.covered_run;
        ray1_[q] ^= bit;
        if (a) ray2_[q] |= bit;
        covered = 0;
        return true;
      });
    }
  }
  st.ms_rays = ms_since(mark);

  // What the depth camera has entered is forgotten where the LiDAR looks through or sees something itself.
  mark = Clock::now();
  const size_t columns = occupied_.size();
  std::vector<uint64_t>& through = through_[scan_ % 3];
  for (size_t q = 0; q < columns; ++q) {
    const uint64_t crossed = ray1_[q] | ray2_[q];
    if (const uint64_t bits = near_[q] & (crossed | hit_[q])) clear_levels(q, bits);
    through[q] = crossed;
  }

  // Returns next to somebody who walks. Not only what is above the ankles counts: shoes are higher than a step.
  static thread_local std::vector<uint8_t> on_track;
  on_track.assign(n, 0);
  for (const V3& k : walking(t))
    for (size_t i = 0; i < n; ++i)
      if (hits[i] >= 0 && xyz[3 * i + 2] > float(foot.z()) + kSole && std::hypot(xyz[3 * i] - k.x(), xyz[3 * i + 1] - k.y()) < k.z()) on_track[i] = 1;

  // Moving-object seeds are judged against the evidence from earlier scans. A place that has just come out of a shadow is
  // not known to be free. If somebody walks there, half of the person would be missing and the rest would seem to swerve.
  dyn_index_.clear();
  const int reach = cfg_.static_reach;
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0 || (odds_[size_t(hits[i])] > cfg_.confident_free && !on_track[i])) continue;
    const float* p = xyz + 3 * i;
    const int x = ifloor(p[0] * inv_), y = ifloor(p[1] * inv_), z = ifloor(p[2] * inv_);
    // Rays that pass just beside the edge of a static thing keep emptying the voxels which that edge touches.
    bool clean = true;
    for (int dx = -reach; dx <= reach && clean; ++dx)
      for (int dy = -reach; dy <= reach && clean; ++dy) {
        if (!inside(x + dx, y + dy, z)) continue;
        const float* odds = &odds_[column(x + dx, y + dy) * kLevels];
        for (int dz = -1; dz <= 1; ++dz)
          if (z + dz >= bz_ && z + dz < bz_ + kLevels && odds[level(z + dz)] > 0.f) {
            clean = false;
            break;
          }
      }
    if (clean) dyn_index_.push_back(int32_t(i));
  }
  st.dynamic_points = int(dyn_index_.size());

  const float fresh_need = (float(cfg_.min_recent_hits) - 0.5f) * kReturn, confirmed = (float(cfg_.confirmed_hits) - 0.5f) * kReturn;
  for (size_t q = 0; q < columns; ++q) {
    const uint64_t crossed = through[q];
    if (!crossed) continue;
    st.voxels_touched += __builtin_popcountll(crossed);
    const uint64_t many = ray1_[q] & ray2_[q];
    float* odds = &odds_[q * kLevels];
    for (uint64_t r = crossed & ~empty_[q]; r; r &= r - 1) {
      const int z = __builtin_ctzll(r);
      // A single ray that grazes a voxel is weak evidence; several rays through it are not.
      const float v = odds[z] + ((many >> z) & 1 ? cfg_.miss : 0.5f * cfg_.miss);
      odds[z] = std::max(cfg_.lo, v);
      if (v <= cfg_.lo) empty_[q] |= 1ull << z;
    }
    for (uint64_t r = crossed & known_[q]; r; r &= r - 1) {
      const int z = __builtin_ctzll(r);
      const uint64_t bit = 1ull << z;
      if (odds[z] >= cfg_.occupied) continue;
      occupied_[q] &= ~bit;
      if (odds[z] >= 0.f) continue;
      const size_t k = q * kLevels + size_t(z);
      if (recent_[k] >= confirmed && now - last_hit_[k] <= float(cfg_.confirmed_hold)) continue;
      known_[q] &= ~bit, fresh_[q] &= ~bit;
      count_[k] = 0, zmean_[k] = 0.f, recent_[k] = 0, last_hit_[k] = kNever;
      ++st.cleared;
      auto unwrap = [](int a, int base, int m) { return base + ((a - base) & (m - 1)); };  // torus -> world index
      cleared_.push_back(unwrap(int(q >> sy_), bx_, cfg_.nx));
      cleared_.push_back(unwrap(int(q & size_t(cfg_.ny - 1)), by_, cfg_.ny));
      cleared_.push_back(unwrap(z, bz_, kLevels));
    }
  }

  // Fresh returns block at once; the flag expires early when they are not confirmed.
  auto expire = [&](const std::vector<uint32_t>& list, float hold, float below) {
    for (uint32_t k : list)
      if (now - last_hit_[k] > hold && recent_[k] < below) fresh_[k / kLevels] &= ~(1ull << (k % kLevels));
  };
  for (; settled_ < fresh_log_.size() && now - fresh_log_[settled_].first > float(cfg_.obstacle_hold); ++settled_)
    expire(fresh_log_[settled_].second, float(cfg_.obstacle_hold), confirmed);
  while (!fresh_log_.empty() && now - fresh_log_.front().first > float(std::max(cfg_.confirmed_hold, cfg_.obstacle_hold))) {
    expire(fresh_log_.front().second, float(cfg_.confirmed_hold), 1e9f);
    fresh_log_.pop_front();
    if (settled_) --settled_;
  }
  fresh_log_.emplace_back(now, std::vector<uint32_t>());
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0) continue;
    const size_t k = size_t(hits[i]), q = k / kLevels;
    const uint64_t bit = 1ull << (k % kLevels);
    if (on_track[i] && !(occupied_[q] & bit)) continue;  // the robot gets the track instead of a wall that somebody leaves behind
    const float z = xyz[3 * i + 2] - std::floor(xyz[3 * i + 2] * inv_) * cell;
    const int c = std::min<int>(count_[k], 50);
    zmean_[k] += (z - zmean_[k]) / float(c + 1);
    if (count_[k] < 255) ++count_[k];
    if (last_hit_[k] != now) recent_[k] = uint16_t(float(recent_[k]) * std::exp((last_hit_[k] - now) / float(cfg_.evidence_time)));
    recent_[k] = uint16_t(std::min(int(recent_[k]) + int(kReturn), 65000));
    if (recent_[k] >= fresh_need) fresh_[q] |= bit;
    if (last_hit_[k] != now) {  // evidence counts once per scan
      odds_[k] = std::min(cfg_.hi, odds_[k] + (odds_[k] < cfg_.confident_free * 0.5f ? cfg_.hit_in_free : cfg_.hit));
      last_hit_[k] = now;
      known_[q] |= bit;
      empty_[q] &= ~bit;
      if (odds_[k] >= cfg_.occupied) occupied_[q] |= bit;
      fresh_log_.back().second.push_back(uint32_t(k));
    }
  }
  st.ms_update = ms_since(mark);

  mark = Clock::now();
  add_near(t, near, n_near, lens);
  // Ground that was only assumed does not exist where rays pass well below it. Two scans have to say so.
  for (size_t q = 0; q < columns; ++q) {
    if (!assumed_[q]) continue;
    const int below = std::clamp(ifloor((assumed_z_[q] - float(cfg_.drop_height)) * inv_) - bz_, 0, kLevels - 1);
    if (window(through[q] | near_ray_[q]) & ((1ull << below) - 1)) assumed_[q] = uint8_t(std::min(assumed_[q] + 1, 3));
  }
  st.ms_near = ms_since(mark);

  mark = Clock::now();
  analyse_ground(t, foot);
  st.ms_ground = ms_since(mark);
  mark = Clock::now();
  distances();
  find_blind_edges(t, xyz, n, origin, foot);
  st.ms_esdf = ms_since(mark);
  mark = Clock::now();
  track(t, xyz, n, origin, foot);
  st.tracks = int(tracks_.size());
  st.ms_tracks = ms_since(mark);
  st.ms_total = ms_since(start);
  return st;
}

void LocalMap::add_near(double t, const float* xyz, size_t n, const V3& lens) {
  near_index_.clear();
  std::fill(near_ray_.begin(), near_ray_.end(), 0);
  const V3f o = lens.cast<float>();
  if (!n || !inside(ifloor(o.x() * inv_), ifloor(o.y() * inv_), ifloor(o.z() * inv_))) return;
  std::fill(near_hit_.begin(), near_hit_.end(), 0);
  const float now = float(t - t_ref_), cell = float(cfg_.cell);
  const std::vector<V3> walkers = walking(t);
  static thread_local std::vector<int32_t> hits;
  hits.assign(n, -1);
  for (size_t i = 0; i < n; ++i) {
    const float* p = xyz + 3 * i;
    const int x = ifloor(p[0] * inv_), y = ifloor(p[1] * inv_), z = ifloor(p[2] * inv_);
    if (!inside(x, y, z)) continue;
    const size_t q = column(x, y);
    near_hit_[q] |= level_bit(z);
    // Somebody who walks is in the list of tracks and must not leave a wall behind.
    if (std::none_of(walkers.begin(), walkers.end(), [&](const V3& k) { return std::hypot(p[0] - k.x(), p[1] - k.y()) < k.z(); }))
      hits[i] = int32_t(q * kLevels + level(z));
  }
  for (size_t i = 0; i < n; ++i) {
    int covered = 0;
    walk(o, V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]), float(cfg_.near_margin), kInf, [&](size_t q, uint64_t bit) {
      if (near_hit_[q] & bit) return true;
      if (near_ray_[q] & bit) return ++covered < cfg_.covered_run;
      near_ray_[q] |= bit;
      covered = 0;
      return true;
    });
  }
  for (size_t q = 0; q < near_.size(); ++q)
    for (uint64_t r = near_ray_[q] & near_[q]; r; r &= r - 1) {
      const uint64_t bit = r & -r;
      float& odds = odds_[q * kLevels + size_t(__builtin_ctzll(r))];
      odds -= cfg_.near_step;
      if (odds < cfg_.occupied) occupied_[q] &= ~bit;
      if (odds <= 0.f) clear_levels(q, bit);
    }
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0) continue;
    const size_t k = size_t(hits[i]), q = k / kLevels;
    const uint64_t bit = 1ull << (k % kLevels);
    if (known_[q] & bit) continue;                                                     // the LiDAR knows it already
    if ((through_[0][q] | through_[1][q] | through_[2][q]) & bit) continue;            // the LiDAR has just looked through it
    if (!(near_[q] & bit)) clear_levels(q, bit), near_[q] |= bit;
    const float z = xyz[3 * i + 2] - std::floor(xyz[3 * i + 2] * inv_) * cell;
    zmean_[k] += (z - zmean_[k]) / float(std::min<int>(count_[k], 50) + 1);
    if (count_[k] < 255) ++count_[k];
    if (last_hit_[k] != now) {  // evidence counts once per picture
      recent_[k] = uint16_t(float(recent_[k]) * std::exp((last_hit_[k] - now) / float(cfg_.evidence_time)));
      odds_[k] = std::min(cfg_.near_hi, odds_[k] + cfg_.near_step);
      last_hit_[k] = now;
      if (odds_[k] >= cfg_.occupied) occupied_[q] |= bit;
    }
    recent_[k] = uint16_t(std::min(int(recent_[k]) + int(kReturn), 65000));
  }
  for (size_t i = 0; i < n; ++i)
    if (hits[i] >= 0 && ((occupied_[size_t(hits[i]) / kLevels] | fresh_[size_t(hits[i]) / kLevels]) >> (hits[i] % kLevels) & 1))
      near_index_.push_back(int32_t(i));
}

NearOffset LocalMap::near_offset(const float* xyz, size_t n, const V3& origin) const {
  std::vector<V3> pairs;  // place relative to the origin, height above the ground of the LiDAR
  for (size_t i = 0; i < n; ++i, xyz += 3) {
    const int x = ifloor(xyz[0] * inv_), y = ifloor(xyz[1] * inv_);
    if (!placed_ || !inside(x, y, bz_)) continue;
    const size_t cell = size_t(y - by_) * size_t(cfg_.nx) + size_t(x - bx_);
    if (state_[cell] != kFree) continue;
    const int z = ifloor(ground_[cell] * inv_);
    if (!(known_[column(x, y)] & (level_bit(z - 1) | level_bit(z) | level_bit(z + 1)))) continue;  // known by other means
    pairs.emplace_back(xyz[0] - origin.x(), xyz[1] - origin.y(), xyz[2] - ground_[cell]);
  }
  NearOffset out;
  // Things on the floor are no floor: only points close to the plane count, closer from one round to the next.
  for (const double gate : {0.10, 0.10, 0.06, 0.04, 0.03, 0.03}) {
    auto rest = [&](const V3& p) { return p.z() - out.height - out.slope_x * p.x() - out.slope_y * p.y(); };
    int used = 0;
    double w = 0, square = 0;
    V3 sum = V3::Zero();
    M3 outer = M3::Zero();
    for (const V3& p : pairs) {
      const double r = std::fabs(rest(p));
      if (r > gate) continue;
      const double k = std::min(1.0, 0.015 / std::max(r, 1e-9));
      ++used, w += k, square += r * r, sum += k * p, outer += k * p * p.transpose();
    }
    out.pairs = used;
    if (used < 3) return out;
    out.rms = std::sqrt(square / used);
    const V3 mean = sum / w;
    M3 c = outer / w - mean * mean.transpose();
    c(0, 0) += 1e-3, c(1, 1) += 1e-3;  // a strip of 3 cm says nothing about the slope across it
    const Eigen::Vector2d slope = c.topLeftCorner<2, 2>().ldlt().solve(c.topRightCorner<2, 1>());
    out.slope_x = slope.x(), out.slope_y = slope.y();
    out.height = mean.z() - slope.dot(mean.head<2>());
  }
  return out;
}

// Region growing from the feet. Ground is whatever continuous surface the robot can step onto, so
// ramps work, table tops and ceilings are never mistaken for ground, and a hole shows up as a border.
void LocalMap::analyse_ground(double t, const V3& foot) {
  const int w = cfg_.nx, h = cfg_.ny;
  const float cell = float(cfg_.cell);
  (void)t;
  std::fill(state_.begin(), state_.end(), uint8_t(kUnknown));
  std::fill(ground_.begin(), ground_.end(), std::numeric_limits<float>::quiet_NaN());
  // Solid voxels z0..z1 of a column; bit i stands for level bz_ + i.
  auto solid = [&](size_t q, int z0, int z1) -> uint64_t {
    z0 = std::max(z0 - bz_, 0), z1 = std::min(z1 - bz_, kLevels - 1);
    if (z0 > z1) return 0;
    return window(occupied_[q] | fresh_[q]) & (~0ull << z0) & (~0ull >> (kLevels - 1 - z1));
  };
  // Decides the state of one column given the height of the ground it is entered from.
  auto classify = [&](int gx, int gy, float from, float& height) -> uint8_t {
    const int x = bx_ + gx, y = by_ + gy;
    const float up = float(cfg_.step_height), down = float(cfg_.drop_height);
    float best = std::numeric_limits<float>::quiet_NaN(), below = -std::numeric_limits<float>::infinity();
    const size_t q = column(x, y);
    const uint64_t low = solid(q, ifloor((from - 0.9f) * inv_), ifloor((from + up + cell) * inv_));
    auto mean_height = [&](int i) { return float(bz_ + i) * cell + zmean_[q * kLevels + level(bz_ + i)]; };
    int ib = -1;
    uint64_t surface = low & ~window(near_[q]);  // the floor of the depth camera only counts where the LiDAR has seen none
    auto search = [&] {
      for (uint64_t r = surface; r;) {
        const int top = 63 - __builtin_clzll(r);
        r ^= 1ull << top;
        const float s = mean_height(top);
        if (s > from + up) continue;
        if (s >= from - down) {
          if (!(std::fabs(best - from) <= std::fabs(s - from))) best = s, ib = top;
        } else if (s > below) {
          below = s;
        }
      }
    };
    search();
    if (ib < 0 && surface != low) surface = low & ~surface, search();
    if (ib >= 0) {
      // A surface close to a voxel boundary leaves returns on both sides of it; either side alone is biased.
      float sum = 0, weight = 0;
      for (int i = std::max(ib - 1, 0); i <= std::min(ib + 1, kLevels - 1); ++i) {
        if (!((surface >> i) & 1)) continue;
        const float s = mean_height(i), n = float(std::max<int>(count_[q * kLevels + level(bz_ + i)], 1));
        if (std::fabs(s - best) < cell && s <= from + up && s >= from - down) sum += n * s, weight += n;
      }
      if (weight > 0) best = sum / weight;
    }
    if (assumed_[q] && !std::isfinite(best) && !std::isfinite(below) && std::fabs(assumed_z_[q] - from) < 0.25f)
      (assumed_[q] < 3 ? best : below) = assumed_z_[q];
    const float base = std::isfinite(best) ? best : from;
    height = base;
    const float noisy = base + up + float(cfg_.noise_band);
    uint64_t doubtful = 0;
    for (uint64_t r = solid(q, ifloor((base + up) * inv_), ifloor((base + float(cfg_.robot_height)) * inv_)); r; r &= r - 1) {
      const int i = __builtin_ctzll(r);
      const float s = mean_height(i);
      if (s <= base + up || s >= base + float(cfg_.robot_height)) continue;
      if (s >= noisy) return kObstacle;
      doubtful |= 1ull << i;
    }
    if (doubtful) {
      // Compare with the returns from the ground in the same column, as of the last time it was seen at all.
      const uint64_t floor = solid(q, ifloor((base - down) * inv_), ifloor((base + up) * inv_)) & ~doubtful;
      float seen = kNever;
      for (uint64_t r = doubtful | floor; r; r &= r - 1) seen = std::max(seen, last_hit_[q * kLevels + level(bz_ + __builtin_ctzll(r))]);
      auto returns = [&](uint64_t levels) {
        float n = 0;
        for (uint64_t r = levels; r; r &= r - 1) {
          const size_t k = q * kLevels + level(bz_ + __builtin_ctzll(r));
          n += float(recent_[k]) * std::exp((last_hit_[k] - seen) / float(cfg_.evidence_time));
        }
        return n / kReturn;
      };
      const float above = returns(doubtful), total = above + returns(floor);
      if (above >= float(cfg_.min_recent_hits) - 0.5f && above >= float(cfg_.min_share) * total) return kObstacle;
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
  const float c = float(cfg_.cell);
  // Distance between cell centres minus half a cell approximates the distance to the obstacle surface.
  for (float& v : esdf_) v = std::max(0.f, v * c - 0.5f * c);
}

std::vector<float> LocalMap::unknown_distance() const {
  std::vector<uint8_t> mask(state_.size());
  for (size_t i = 0; i < state_.size(); ++i) mask[i] = state_[i] == kUnknown;
  std::vector<float> out;
  distance_transform(mask.data(), cfg_.nx, cfg_.ny, out);
  for (float& v : out) v = std::max(0.f, (v - 0.5f) * float(cfg_.cell));
  return out;
}


// Until somebody is known to walk, the returns count as a thing. Where nothing comes back from behind, no ray would ever
// take that away again. Where there is nothing above the knees it may be something low: people step over that, and the
// robot may be too close to see it once more.
void LocalMap::vacate(const Eigen::Vector2d& a, const Eigen::Vector2d& b, double radius, double floor) {
  const Eigen::Vector2d d = b - a;
  const double square = std::max(d.squaredNorm(), 1e-9);
  auto band = [&](double low, double high) {
    uint64_t bits = 0;
    for (int z = std::max(ifloor((floor + low) * inv_), bz_); z <= std::min(ifloor((floor + high) * inv_), bz_ + kLevels - 1); ++z) bits |= level_bit(z);
    return bits;
  };
  const uint64_t body = band(0.5, 2.2), all = band(kSole, 2.2);
  for (int y = ifloor((std::min(a.y(), b.y()) - radius) * inv_); y <= ifloor((std::max(a.y(), b.y()) + radius) * inv_); ++y)
    for (int x = ifloor((std::min(a.x(), b.x()) - radius) * inv_); x <= ifloor((std::max(a.x(), b.x()) + radius) * inv_); ++x) {
      if (!inside(x, y, bz_)) continue;
      const Eigen::Vector2d q = (Eigen::Vector2d(x, y).array() + 0.5) * cfg_.cell;
      if ((q - a - std::clamp((q - a).dot(d) / square, 0.0, 1.0) * d).norm() > radius) continue;
      const size_t c = column(x, y);
      const uint64_t left = known_[c] & body ? known_[c] & all : 0;
      for (uint64_t r = left; r; r &= r - 1) {
        const int l = __builtin_ctzll(r);
        cleared_.push_back(x), cleared_.push_back(y), cleared_.push_back(bz_ + ((l - bz_) & (kLevels - 1)));
      }
      clear_levels(c, left);
    }
}

std::vector<V3> LocalMap::walking(double t) const {
  std::vector<V3> out;
  for (const Track& k : tracks_) {
    if (!k.walks || t - k.fast >= cfg_.turning_time) continue;     // from now on an obstacle, so that he is always one of the two
    const Eigen::Vector2d p = k.p + k.v * (t - k.t);
    out.emplace_back(p.x(), p.y(), k.radius + 0.25);
  }
  return out;
}

// Somebody who steps out from behind something is first seen at close range, so the robot has to know such places. What
// the last scan could not see follows from the closest return per direction, at the heights that hide a person. Somebody
// who walks about hides others too, but if that counted, the robot would be slow whenever it has to get out of the way.
void LocalMap::find_blind_edges(double t, const float* xyz, size_t n, const V3& origin, const V3& foot) {
  blind_.clear();
  if (cfg_.blind_range <= 0) return;
  constexpr int kBins = 720;
  const float scale = float(kBins / (2 * M_PI)), low = float(foot.z() + cfg_.blind_low), high = float(foot.z() + cfg_.blind_high);
  auto bin = [&](float dx, float dy) { return std::clamp(int((std::atan2(dy, dx) + float(M_PI)) * scale), 0, kBins - 1); };
  std::array<float, kBins> first, second, see;
  first.fill(kInf), second.fill(kInf);
  const std::vector<V3> people = walking(t);
  for (size_t i = 0; i < n; ++i) {
    const float* p = xyz + 3 * i;
    if (p[2] < low || p[2] > high) continue;
    if (std::any_of(people.begin(), people.end(), [&](const V3& k) { return std::hypot(p[0] - k.x(), p[1] - k.y()) < k.z(); })) continue;
    const float dx = p[0] - float(origin.x()), dy = p[1] - float(origin.y()), r = std::sqrt(dx * dx + dy * dy);
    const size_t b = size_t(bin(dx, dy));
    if (r < first[b]) second[b] = first[b], first[b] = r;
    else second[b] = std::min(second[b], r);
  }
  // A single return may be dust. Directions without returns between two with returns are gaps in the scan pattern.
  for (size_t b = 0; b < kBins; ++b) see[b] = second[b] < kInf ? second[b] : first[b];
  const std::array<float, kBins> seen = see;
  for (int b = 0; b < kBins; ++b) {
    if (seen[size_t(b)] < kInf) continue;
    float l = kInf, r = kInf;
    for (int k = 1; k <= 3 && !(l < kInf); ++k) l = seen[size_t((b - k + kBins) % kBins)];
    for (int k = 1; k <= 3 && !(r < kInf); ++k) r = seen[size_t((b + k) % kBins)];
    if (l < kInf && r < kInf) see[size_t(b)] = std::min(l, r);
  }

  const float cell = float(cfg_.cell), range = float(cfg_.blind_range), room = float(cfg_.blind_room);
  const int reach = int(range / cell) + 1, w = cfg_.nx, h = cfg_.ny;
  const int cx = ifloor(float(origin.x()) * inv_) - bx_, cy = ifloor(float(origin.y()) * inv_) - by_;
  const int x0 = std::max(cx - reach, 1), x1 = std::min(cx + reach, w - 2), y0 = std::max(cy - reach, 1), y1 = std::min(cy + reach, h - 2);
  if (x0 > x1 || y0 > y1) return;
  static thread_local std::vector<uint8_t> view;  // 1: could not be seen, 2: seen and free
  view.assign(state_.size(), 0);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const size_t i = size_t(y) * size_t(w) + size_t(x);
      if (state_[i] != kFree && state_[i] != kUnknown) continue;
      const float dx = (float(bx_ + x) + 0.5f) * cell - float(origin.x()), dy = (float(by_ + y) + 0.5f) * cell - float(origin.y());
      const float r = std::sqrt(dx * dx + dy * dy);
      if (r > range || r < 0.4f) continue;
      if (r > see[size_t(bin(dx, dy))] + 0.15f) view[i] = 1;
      else if (state_[i] == kFree) view[i] = 2;
    }
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const size_t i = size_t(y) * size_t(w) + size_t(x);
      if (view[i] != 1 || esdf_[i] < room) continue;
      if (view[i - 1] != 2 && view[i + 1] != 2 && view[i - size_t(w)] != 2 && view[i + size_t(w)] != 2) continue;
      blind_.push_back((float(bx_ + x) + 0.5f) * cell);
      blind_.push_back((float(by_ + y) + 0.5f) * cell);
    }
}

void LocalMap::track(double t, const float* xyz, size_t n, const V3& origin, const V3& foot) {
  // Clusters of moving returns on a coarse 2D grid.
  struct Cluster {
    std::vector<int32_t> cells;
    Eigen::Vector2d centre = Eigen::Vector2d::Zero(), mean = Eigen::Vector2d::Zero();  // of the person, of the returns
    double radius = 0, size = 0, z0 = 1e9, z1 = -1e9;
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
    std::vector<uint8_t> seen(key.size(), 0);
    std::vector<float> depth, side;
    for (size_t s = 0; s < key.size(); ++s) {
      if (seen[s]) continue;
      seen[s] = 1;
      clusters.emplace_back();
      Cluster& c = clusters.back();
      c.cells.push_back(int32_t(s));
      for (size_t next = 0; next < c.cells.size(); ++next) {
        const size_t a = size_t(c.cells[next]);
        c.n += int(span[a].second - span[a].first);
        int x, y, z;
        unpack_key(key[a], x, y, z);
        for (int dx = -1; dx <= 1; ++dx)
          for (int dy = -1; dy <= 1; ++dy) {
            const auto it = std::lower_bound(key.begin(), key.end(), pack_key(x + dx, y + dy, 0));
            if (it == key.end() || *it != pack_key(x + dx, y + dy, 0)) continue;
            const size_t b = size_t(it - key.begin());
            if (!seen[b]) seen[b] = 1, c.cells.push_back(int32_t(b));
          }
      }
      // Only the side that faces the sensor is visible. The middle of the returns is therefore too close by about half
      // the radius, and in a direction that turns while the two pass each other, which looks like a velocity.
      Eigen::Vector2d& mean = c.mean;
      for (int32_t a : c.cells)
        for (size_t i = span[size_t(a)].first; i < span[size_t(a)].second; ++i) mean += Eigen::Vector2d(xyz[3 * cells[i].second], xyz[3 * cells[i].second + 1]);
      mean /= double(c.n);
      const Eigen::Vector2d o = origin.head<2>();
      const Eigen::Vector2d u = (mean - o).norm() > 1e-3 ? Eigen::Vector2d((mean - o).normalized()) : Eigen::Vector2d::UnitX(), w(-u.y(), u.x());
      depth.clear(), side.clear();
      for (int32_t a : c.cells)
        for (size_t i = span[size_t(a)].first; i < span[size_t(a)].second; ++i) {
          const float* q = xyz + 3 * cells[i].second;
          const Eigen::Vector2d d = Eigen::Vector2d(q[0], q[1]) - o;
          depth.push_back(float(d.dot(u))), side.push_back(float(d.dot(w)));
          c.z0 = std::min(c.z0, double(q[2])), c.z1 = std::max(c.z1, double(q[2]));
        }
      // Quantiles, because the very first return is an extreme of the range noise and a few returns may be from the
      // thing next to the person.
      auto quantile = [&](std::vector<float>& v, int k) {
        std::nth_element(v.begin(), v.begin() + k, v.end());
        return double(v[size_t(k)]);
      };
      const double near = quantile(depth, c.n / 10), far = quantile(depth, c.n - 1 - c.n / 40);
      const double right = quantile(side, c.n / 40), left = quantile(side, c.n - 1 - c.n / 40);
      c.radius = std::clamp(0.53 * (left - right), 0.15, 0.7);
      c.size = std::max(far - near, left - right);
      // Where something closer covers one side, the last return is not the edge of the person. Without this, somebody
      // who comes out from behind a pillar seems to walk at half the speed. The visible side and a usual width tell more.
      const double strip = 0.10 / std::max(near, 0.3), tl = left / near, tr = right / near;
      int cover_left = 0, cover_right = 0, open_left = 0, open_right = 0;
      if (near > 0.4 && c.n >= cfg_.min_cluster_points / 2)
        for (size_t i = 0; i < n; ++i) {
          const float* q = xyz + 3 * i;
          if (q[2] < c.z0 || q[2] > c.z1) continue;
          const Eigen::Vector2d d = Eigen::Vector2d(q[0], q[1]) - o;
          const double along = d.dot(u);
          if (along < 0.2) continue;
          const double tangent = d.dot(w) / along;
          if (tangent > tl && tangent < tl + strip) ++(along < near - 0.25 ? cover_left : open_left);
          if (tangent < tr && tangent > tr - strip) ++(along < near - 0.25 ? cover_right : open_right);
        }
      const bool hidden_left = cover_left > 2 && cover_left > open_left, hidden_right = cover_right > 2 && cover_right > open_right;
      double middle = 0.5 * (left + right);
      if (hidden_left != hidden_right) {
        c.radius = std::max(c.radius, cfg_.usual_radius);
        middle = hidden_left ? right + c.radius : left - c.radius;
      }
      c.centre = o + u * std::max(near + c.radius, 0.5 * (near + far)) + w * middle;
    }
  }

  // Constant-velocity Kalman filter per object.
  auto predict = [&](const Track& k, double dt, Eigen::Vector4d& x, Eigen::Matrix4d& P) {
    x << k.p + k.v * dt, k.v;
    Eigen::Matrix4d F = Eigen::Matrix4d::Identity();
    F(0, 2) = F(1, 3) = dt;
    const double q = cfg_.track_accel * cfg_.track_accel;
    Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
    for (int a = 0; a < 2; ++a) {
      Q(a, a) = q * dt * dt * dt / 3;
      Q(a, a + 2) = Q(a + 2, a) = q * dt * dt / 2;
      Q(a + 2, a + 2) = q * dt;
    }
    P = F * k.P * F.transpose() + Q;
  };
  // Of a thing, or of somebody who stands, a few returns now and then fall beside the voxels that the map has for them. That is
  // the edge and no step: somebody who stands would seem to walk again, and at any speed.
  std::vector<uint8_t> used(clusters.size(), 0);
  const std::vector<V3> walkers = walking(t);
  for (size_t c = 0; c < clusters.size(); ++c) {
    const Eigen::Vector2d& m = clusters[c].mean;
    if (clusters[c].n < cfg_.min_cluster_points / 2 || std::any_of(walkers.begin(), walkers.end(), [&](const V3& k) { return (k.head<2>() - m).norm() < k.z(); })) continue;
    int all = 0;
    for (size_t i = 0; i < n; ++i) all += xyz[3 * i + 2] > foot.z() + 0.3 && std::hypot(xyz[3 * i] - m.x(), xyz[3 * i + 1] - m.y()) < 0.35;
    used[c] = clusters[c].n < cfg_.min_moving_share * all;
  }
  const double r2 = cfg_.track_noise * cfg_.track_noise;
  struct Pair {
    double d2;
    size_t track, cluster;
  };
  std::vector<Pair> pairs;
  for (size_t j = 0; j < tracks_.size(); ++j) {
    Eigen::Vector4d x;
    Eigen::Matrix4d P;
    predict(tracks_[j], t - tracks_[j].t, x, P);
    const Eigen::Matrix2d S = P.topLeftCorner<2, 2>() + Eigen::Matrix2d::Identity() * r2, I = S.inverse();
    for (size_t c = 0; c < clusters.size(); ++c) {
      if (used[c] || clusters[c].n < cfg_.min_cluster_points / 2) continue;
      const Eigen::Vector2d e = clusters[c].centre - x.head<2>();
      // Somebody may turn round on the spot, which the filter does not expect; the plain distance allows for it.
      if (const double d2 = e.dot(I * e); e.norm() < cfg_.association_gate && (d2 < 16.0 || e.norm() < 0.25)) pairs.push_back({d2, j, c});
    }
  }
  std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.d2 < b.d2; });
  std::vector<uint8_t> updated(tracks_.size(), 0);
  for (const Pair& pr : pairs) {
    if (used[pr.cluster] || updated[pr.track]) continue;
    used[pr.cluster] = updated[pr.track] = 1;
    Track& k = tracks_[pr.track];
    const Cluster& c = clusters[pr.cluster];
    // A surprise means that the person changed the way of walking: the old velocity is worth little then.
    if (pr.d2 > cfg_.track_surprise) k.P.bottomRightCorner<2, 2>() += Eigen::Matrix2d::Identity() * (0.25 * pr.d2 / cfg_.track_surprise);
    Eigen::Vector4d x;
    Eigen::Matrix4d P;
    predict(k, t - k.t, x, P);
    const Eigen::Matrix2d S = P.topLeftCorner<2, 2>() + Eigen::Matrix2d::Identity() * r2;
    const Eigen::Matrix<double, 4, 2> K = P.leftCols<2>() * S.inverse();
    x += K * (c.centre - x.head<2>());
    P -= K * P.topRows<2>();
    k.p = x.head<2>();
    k.v = x.tail<2>();
    k.P = 0.5 * (P + P.transpose());
    k.t = t;
    ++k.hits;
    k.radius += 0.2 * (std::max(c.radius, 0.2) - k.radius);
    k.z_min = c.z0, k.z_max = c.z1;
  }
  for (size_t i = 0; i < clusters.size(); ++i) {
    const Cluster& c = clusters[i];
    if (used[i] || c.n < cfg_.min_cluster_points || c.z1 - c.z0 < cfg_.min_object_height || c.size > cfg_.max_object_size) continue;
    Track k;
    k.id = next_id_++;
    k.t = k.first_seen = t;
    k.p = k.stood = c.centre;
    k.v.setZero();
    k.P.setZero();
    k.P.topLeftCorner<2, 2>() = Eigen::Matrix2d::Identity() * r2;
    k.P.bottomRightCorner<2, 2>() = Eigen::Matrix2d::Identity() * 1.0;
    k.radius = std::max(c.radius, 0.2);
    k.z_min = c.z0, k.z_max = c.z1;
    k.hits = 1;
    tracks_.push_back(k);
  }
  for (Track& k : tracks_) {
    if (k.t == t && k.hits >= cfg_.confirm_hits && k.v.norm() >= cfg_.moving_speed) k.fast = t;
    const bool walks = t - k.fast < cfg_.turning_time;
    if (walks && !k.walks) vacate(k.stood - 0.3 * k.v.normalized(), k.p, k.radius + 0.1, foot.z());
    if (!walks && k.walks) k.stood = k.p;
    k.walks = walks;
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
      for (int z = bz_; z < bz_ + kLevels; ++z) {
        const size_t q = column(x, y), k = q * kLevels + level(z);
        if (!(occupied_[q] & level_bit(z))) continue;
        out.insert(out.end(), {(float(x) + 0.5f) * c, (float(y) + 0.5f) * c, float(z) * c + zmean_[k], odds_[k]});
      }
  return out;
}

}  // namespace g1rt
