#include "g1rt/local_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "g1rt/edt.hpp"

namespace g1rt {
namespace {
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
  for (auto* v : {&occupied_, &fresh_, &known_, &empty_, &hit_, &ray1_, &ray2_}) v->assign(m, 0);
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
  for (auto* v : {&occupied_, &fresh_, &known_, &empty_}) (*v)[q] &= ~bits;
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

LocalMapStats LocalMap::update(double t, const float* xyz, size_t n, const V3& origin, const V3& foot) {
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
    const float rmax = float(cfg_.max_clear_range), margin = float(cfg_.end_margin), far = float(cfg_.dense_clear_range);
    const int lo[3] = {bx_, by_, bz_}, hi[3] = {bx_ + cfg_.nx - 1, by_ + cfg_.ny - 1, bz_ + kLevels - 1};
    for (size_t i = 0; i < n; ++i) {
      const V3f d = V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) - o;
      const float len = d.norm();
      float reach = std::min(len - margin, rmax);
      if (i % size_t(cfg_.far_stride)) reach = std::min(reach, far);
      if (!(reach > cell)) continue;
      const V3f u = d / len;
      // Clip the far end to the window, which is convex and contains the sensor.
      for (int k = 0; k < 3; ++k) {
        if (std::fabs(u[k]) < 1e-9f) continue;
        const float bound = u[k] > 0 ? float(hi[k] + 1) * cell : float(lo[k]) * cell;
        reach = std::min(reach, (bound - o[k]) / u[k] - 1e-3f);
      }
      if (!(reach > cell)) continue;
      const V3f e = o + u * reach;
      int c[3], step[3];
      float tm[3], td[3];
      for (int k = 0; k < 3; ++k) {
        c[k] = std::clamp(ifloor(e[k] * inv_), lo[k], hi[k]);
        if (std::fabs(u[k]) < 1e-9f) {
          step[k] = 0;
          tm[k] = td[k] = std::numeric_limits<float>::infinity();
        } else {  // direction -u
          step[k] = u[k] > 0 ? -1 : 1;
          const float edge = float(c[k] + (u[k] > 0 ? 0 : 1)) * cell;
          tm[k] = (e[k] - edge) / u[k];
          td[k] = cell / std::fabs(u[k]);
        }
      }
      int covered = 0;
      float s = 0;
      while (s < reach) {
        const size_t q = column(c[0], c[1]);
        const uint64_t bit = level_bit(c[2]);
        if (!(hit_[q] & bit)) {
          const uint64_t a = ray1_[q] & bit, b = ray2_[q] & bit;
          if (a && b) {
            if (++covered >= cfg_.covered_run) break;
          } else {
            ray1_[q] ^= bit;
            if (a) ray2_[q] |= bit;
            covered = 0;
          }
        }
        const int a = tm[0] < tm[1] ? (tm[0] < tm[2] ? 0 : 2) : (tm[1] < tm[2] ? 1 : 2);
        s = tm[a];
        tm[a] += td[a];
        c[a] += step[a];
        if (c[a] < lo[a] || c[a] > hi[a]) break;
      }
    }
  }
  st.ms_rays = ms_since(mark);

  // Moving-object seeds are judged against the evidence from earlier scans.
  mark = Clock::now();
  dyn_index_.clear();
  const int nb[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
  for (size_t i = 0; i < n; ++i) {
    if (hits[i] < 0 || odds_[size_t(hits[i])] > cfg_.confident_free) continue;
    const float* p = xyz + 3 * i;
    const int x = ifloor(p[0] * inv_), y = ifloor(p[1] * inv_), z = ifloor(p[2] * inv_);
    bool clean = true;
    for (const auto& b : nb)
      if (inside(x + b[0], y + b[1], z + b[2]) && odds_[column(x + b[0], y + b[1]) * kLevels + level(z + b[2])] > 0.f) {
        clean = false;
        break;
      }
    if (clean) dyn_index_.push_back(int32_t(i));
  }
  st.dynamic_points = int(dyn_index_.size());

  const float fresh_need = (float(cfg_.min_recent_hits) - 0.5f) * kReturn, confirmed = (float(cfg_.confirmed_hits) - 0.5f) * kReturn;
  const size_t columns = occupied_.size();
  for (size_t q = 0; q < columns; ++q) {
    const uint64_t crossed = ray1_[q] | ray2_[q];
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

  // Returns on objects that are already tracked as moving do not become instant obstacles, otherwise the
  // robot would see a wall wherever a person has been during the last moments. The planner gets the track.
  static thread_local std::vector<uint8_t> on_track;
  on_track.assign(n, 0);
  for (const Track& k : tracks_) {
    if (k.hits < cfg_.confirm_hits || k.v.norm() < cfg_.moving_speed) continue;
    const Eigen::Vector2d p = k.p + k.v * (t - k.t);
    const double r = k.radius + 0.25;
    for (int32_t i : dyn_index_)
      if ((Eigen::Vector2d(xyz[3 * i], xyz[3 * i + 1]) - p).squaredNorm() < r * r) on_track[size_t(i)] = 1;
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
    const float z = xyz[3 * i + 2] - std::floor(xyz[3 * i + 2] * inv_) * cell;
    const int c = std::min<int>(count_[k], 50);
    zmean_[k] += (z - zmean_[k]) / float(c + 1);
    if (count_[k] < 255) ++count_[k];
    if (last_hit_[k] != now) recent_[k] = uint16_t(float(recent_[k]) * std::exp((last_hit_[k] - now) / float(cfg_.evidence_time)));
    if (!on_track[i]) {
      recent_[k] = uint16_t(std::min(int(recent_[k]) + int(kReturn), 65000));
      if (recent_[k] >= fresh_need) fresh_[q] |= bit;
    }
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
  const float cell = float(cfg_.cell);
  (void)t;
  std::fill(state_.begin(), state_.end(), uint8_t(kUnknown));
  std::fill(ground_.begin(), ground_.end(), std::numeric_limits<float>::quiet_NaN());
  // Solid voxels z0..z1 of a column; bit i stands for level bz_ + i.
  auto solid = [&](size_t q, int z0, int z1) -> uint64_t {
    z0 = std::max(z0 - bz_, 0), z1 = std::min(z1 - bz_, kLevels - 1);
    if (z0 > z1) return 0;
    uint64_t s = occupied_[q] | fresh_[q];
    const int r = bz_ & (kLevels - 1);
    if (r) s = (s >> r) | (s << (kLevels - r));
    return s & (~0ull << z0) & (~0ull >> (kLevels - 1 - z1));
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
    for (uint64_t r = low; r;) {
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
    if (ib >= 0) {
      // A surface close to a voxel boundary leaves returns on both sides of it; either side alone is biased.
      float sum = 0, weight = 0;
      for (int i = std::max(ib - 1, 0); i <= std::min(ib + 1, kLevels - 1); ++i) {
        if (!((low >> i) & 1)) continue;
        const float s = mean_height(i), n = float(std::max<int>(count_[q * kLevels + level(bz_ + i)], 1));
        if (std::fabs(s - best) < cell && s <= from + up && s >= from - down) sum += n * s, weight += n;
      }
      if (weight > 0) best = sum / weight;
    }
    if (!std::isfinite(best)) {
      if (assumed_[q] && std::fabs(assumed_z_[q] - from) < 0.25f) best = assumed_z_[q];
    }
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
      const uint64_t surface = solid(q, ifloor((base - down) * inv_), ifloor((base + up) * inv_)) & ~doubtful;
      float seen = kNever;
      for (uint64_t r = doubtful | surface; r; r &= r - 1) seen = std::max(seen, last_hit_[q * kLevels + level(bz_ + __builtin_ctzll(r))]);
      auto returns = [&](uint64_t levels) {
        float n = 0;
        for (uint64_t r = levels; r; r &= r - 1) {
          const size_t k = q * kLevels + level(bz_ + __builtin_ctzll(r));
          n += float(recent_[k]) * std::exp((last_hit_[k] - seen) / float(cfg_.evidence_time));
        }
        return n / kReturn;
      };
      const float above = returns(doubtful), total = above + returns(surface);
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
      for (int z = bz_; z < bz_ + kLevels; ++z) {
        const size_t q = column(x, y), k = q * kLevels + level(z);
        if (!(occupied_[q] & level_bit(z))) continue;
        out.insert(out.end(), {(float(x) + 0.5f) * c, (float(y) + 0.5f) * c, float(z) * c + zmean_[k], odds_[k]});
      }
  return out;
}

}  // namespace g1rt
