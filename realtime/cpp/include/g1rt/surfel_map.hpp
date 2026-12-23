// Multi-resolution voxel surfel map for scan-to-map LiDAR registration.
//
// Every voxel keeps a running Gaussian (count, mean, covariance), so insertion is O(1), a voxel
// costs a fixed number of bytes and no raw points are stored. The same point is accumulated at
// several voxel sizes; a query walks from coarse to fine and takes the first planar voxel.
//
// Two properties matter for long-term use on a robot:
//  * A mature voxel stops averaging (it anchors the map and cannot be dragged along by drift),
//    but it is not frozen forever: consistent contradicting evidence resets it, so furniture
//    that has been moved does not poison localisation.
//  * prune() bounds memory by distance and by a hard voxel budget.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "g1rt/flat_hash.hpp"
#include "g1rt/math.hpp"

namespace g1rt {

struct SurfelMapConfig {
  double base_voxel = 0.25;     // finest voxel edge [m]; level l uses base_voxel * 2^l
  int levels = 3;
  double max_thickness = 0.045;  // sqrt(smallest eigenvalue) of a voxel accepted as planar [m]
  double min_spread = 0.04;      // sqrt(middle eigenvalue) relative guard against line-like cells [m]
  int min_points = 6;
  int mature_points = 300;
  double contradiction_sigma = 4.0;
  int contradiction_points = 40;
  double plane_sigma_floor = 0.006;  // systematic error that averaging cannot remove [m]
  double slope_sigma_floor = 0.002;  // the same for the slope: height error over one standard deviation of spread [m]
  double range_noise = 0.02;         // of a single return, along the ray [m]
  double max_range = 80.0;
  int max_age = 0;                   // forget voxels not seen for this many scans; 0 keeps them (odometry tests)
  size_t max_cells = 800000;
};

struct Surfel {
  uint64_t key = 0;
  float mean[3] = {0, 0, 0};           // relative to the voxel centre
  float cov[6] = {0, 0, 0, 0, 0, 0};   // xx xy xz yy yz zz
  float n = 0;
  float normal[3] = {0, 0, 0};
  float e1[3] = {0, 0, 0};             // direction of the largest spread
  float lambda[3] = {0, 0, 0};         // ascending eigenvalues
  float refreshed_at = 0;              // count at the last eigen decomposition
  uint16_t contradictions = 0;
  uint8_t planar = 0;
  uint8_t alive = 0;
  uint32_t stamp = 0;                  // scan index of the last observation
};

struct SurfelMatch {
  V3f normal;
  float distance = 0;   // signed point-to-plane distance
  float variance = 0;   // variance of the plane prediction at the query point
  V3f e1;               // in-plane direction of the largest spread
  float tilt1 = 0, tilt2 = 0;  // variance of the normal's error along e1 and along normal x e1 [rad^2]
  int level = -1;
};

class SurfelMap {
 public:
  explicit SurfelMap(const SurfelMapConfig& c = {}) : cfg_(c) {
    levels_.resize(size_t(cfg_.levels));
    for (int l = 0; l < cfg_.levels; ++l) {
      levels_[size_t(l)].size = cfg_.base_voxel * double(1 << l);
      levels_[size_t(l)].inv = 1.0 / levels_[size_t(l)].size;
    }
  }

  const SurfelMapConfig& config() const { return cfg_; }
  int num_levels() const { return cfg_.levels; }

  void insert_level(int l, const std::vector<V3f>& pts, uint32_t stamp) {
    Level& lv = levels_[size_t(l)];
    for (const V3f& p : pts) insert_point(lv, p, stamp);
  }

  void insert(const std::vector<V3f>& pts, uint32_t stamp, int threads = 1) {
    (void)threads;
#pragma omp parallel for num_threads(threads) schedule(static, 1) if (threads > 1)
    for (int l = 0; l < cfg_.levels; ++l) insert_level(l, pts, stamp);
  }

  // Whether the map has seen the voxel around p (coarsest level) often enough to tell that a point does not fit there.
  bool known(const V3f& p, float points) const {
    const Level& lv = levels_[size_t(cfg_.levels - 1)];
    const int32_t id = lv.index.find(pack_key(ifloor(p.x() * lv.inv), ifloor(p.y() * lv.inv), ifloor(p.z() * lv.inv)));
    return id >= 0 && lv.cells[size_t(id)].n >= points;
  }
  // Plane that explains p. `gate` is the largest accepted |distance| [m]. Coarse planes first: they average more points and
  // guide the registration from further away. Fine planes first show steps that a coarse plane smooths over.
  bool match(const V3f& p, float gate, SurfelMatch& out, bool fine_first = false) const {
    for (int k = cfg_.levels - 1; k >= 0; --k) {
      const int l = fine_first ? cfg_.levels - 1 - k : k;
      if (!match_level(l, p, gate, out)) continue;
      out.level = l;
      return true;
    }
    return false;
  }

  bool match_level(int l, const V3f& p, float gate, SurfelMatch& out) const {
    const Level& lv = levels_[size_t(l)];
    const int x = ifloor(p.x() * lv.inv), y = ifloor(p.y() * lv.inv), z = ifloor(p.z() * lv.inv);
    const int32_t id = lv.index.find(pack_key(x, y, z));
    if (id >= 0) {
      const Surfel& s = lv.cells[size_t(id)];
      if (s.planar && evaluate(lv, s, x, y, z, p, gate, out)) return true;
      if (s.n >= float(cfg_.min_points)) return false;  // structured but not planar
    }
    // Sparse or empty voxel: the surface may continue from the face neighbour that is closest.
    const V3f f(float(p.x() * lv.inv - x) - 0.5f, float(p.y() * lv.inv - y) - 0.5f, float(p.z() * lv.inv - z) - 0.5f);
    int a = 0;
    if (std::fabs(f.y()) > std::fabs(f[a])) a = 1;
    if (std::fabs(f.z()) > std::fabs(f[a])) a = 2;
    if (std::fabs(f[a]) <= 0.2f) return false;
    int q[3] = {x, y, z};
    q[a] += f[a] > 0 ? 1 : -1;
    const int32_t nid = lv.index.find(pack_key(q[0], q[1], q[2]));
    if (nid < 0) return false;
    const Surfel& s = lv.cells[size_t(nid)];
    return s.planar && evaluate(lv, s, q[0], q[1], q[2], p, gate * 0.5f, out);
  }

  void prune(const V3& center, uint32_t now = 0) {
    for (Level& lv : levels_) {
      const double r2 = cfg_.max_range * cfg_.max_range;
      for (size_t i = 0; i < lv.cells.size(); ++i) {
        Surfel& s = lv.cells[i];
        if (!s.alive) continue;
        if (cfg_.max_age > 0 && now > s.stamp + uint32_t(cfg_.max_age)) {
          release(lv, int32_t(i));
          continue;
        }
        int x, y, z;
        unpack_key(s.key, x, y, z);
        const V3 c((x + 0.5) * lv.size, (y + 0.5) * lv.size, (z + 0.5) * lv.size);
        if ((c - center).squaredNorm() > r2) release(lv, int32_t(i));
      }
    }
    size_t total = size();
    if (total <= cfg_.max_cells) return;
    // Over budget: drop the least recently observed voxels.
    std::vector<uint32_t> stamps;
    stamps.reserve(total);
    for (const Level& lv : levels_)
      for (const Surfel& s : lv.cells)
        if (s.alive) stamps.push_back(s.stamp);
    const size_t drop = total - cfg_.max_cells * 9 / 10;
    std::nth_element(stamps.begin(), stamps.begin() + long(drop), stamps.end());
    const uint32_t cut = stamps[drop];
    for (Level& lv : levels_)
      for (size_t i = 0; i < lv.cells.size(); ++i)
        if (lv.cells[i].alive && lv.cells[i].stamp < cut) release(lv, int32_t(i));
  }

  void clear() {
    for (Level& lv : levels_) {
      lv.cells.clear();
      lv.free.clear();
      lv.index.reset(1 << 12);
    }
  }

  size_t size() const {
    size_t n = 0;
    for (const Level& lv : levels_) n += lv.index.size();
    return n;
  }
  size_t bytes() const {
    size_t b = 0;
    for (const Level& lv : levels_)
      b += lv.cells.capacity() * sizeof(Surfel) + lv.index.bytes() + lv.free.capacity() * sizeof(int32_t);
    return b;
  }

  // Planar surfels as rows (x y z nx ny nz thickness count level sx sy sz) for inspection and tests; the last
  // three are the predicted standard deviations of the normal's components.
  std::vector<std::array<float, 12>> export_planes() const {
    std::vector<std::array<float, 12>> out;
    for (int l = 0; l < cfg_.levels; ++l) {
      const Level& lv = levels_[size_t(l)];
      for (const Surfel& s : lv.cells) {
        if (!s.alive || !s.planar) continue;
        int x, y, z;
        unpack_key(s.key, x, y, z);
        float t1, t2;
        tilt_variance(s, t1, t2);
        const V3f e1(s.e1[0], s.e1[1], s.e1[2]), e2 = V3f(s.normal[0], s.normal[1], s.normal[2]).cross(e1);
        const V3f sd = (t1 * e1.cwiseAbs2() + t2 * e2.cwiseAbs2()).cwiseSqrt();
        out.push_back({float((x + 0.5) * lv.size) + s.mean[0], float((y + 0.5) * lv.size) + s.mean[1],
                       float((z + 0.5) * lv.size) + s.mean[2], s.normal[0], s.normal[1], s.normal[2],
                       std::sqrt(std::max(0.f, s.lambda[0])), s.n, float(l), sd.x(), sd.y(), sd.z()});
      }
    }
    return out;
  }

 private:
  struct Level {
    double size = 0, inv = 0;
    FlatHash index;
    std::vector<Surfel> cells;
    std::vector<int32_t> free;
  };

  bool evaluate(const Level& lv, const Surfel& s, int x, int y, int z, const V3f& p, float gate,
                SurfelMatch& out) const {
    const float h = float(lv.size);
    const float dx = p.x() - (float(x) + 0.5f) * h - s.mean[0];
    const float dy = p.y() - (float(y) + 0.5f) * h - s.mean[1];
    const float dz = p.z() - (float(z) + 0.5f) * h - s.mean[2];
    const float dist = dx * s.normal[0] + dy * s.normal[1] + dz * s.normal[2];
    if (std::fabs(dist) > gate) return false;
    // Regression-style leverage: the plane is best known at the centroid and gets less certain
    // when it is extrapolated away from it.
    const float a = dx * s.e1[0] + dy * s.e1[1] + dz * s.e1[2];
    const float inplane2 = std::max(0.f, dx * dx + dy * dy + dz * dz - dist * dist - a * a);
    const float l0 = std::max(s.lambda[0], 1e-6f);
    const float lever = 1.f + a * a / std::max(s.lambda[2], l0) + inplane2 / std::max(s.lambda[1], l0);
    const float floor2 = float(cfg_.plane_sigma_floor * cfg_.plane_sigma_floor);
    out.normal = V3f(s.normal[0], s.normal[1], s.normal[2]);
    out.distance = dist;
    out.variance = l0 / s.n * lever + floor2;
    out.e1 = V3f(s.e1[0], s.e1[1], s.e1[2]);
    tilt_variance(s, out.tilt1, out.tilt2);
    return true;
  }

  // Variance of the slope error of the fitted plane along e1 and along normal x e1. Four sources: independent
  // noise, which averages out with the count; errors shared by all points of a scan (pose, calibration); a cell
  // that is thicker than range noise explains, because it mixes two surfaces (floor and wall meet there and give
  // a slanted plane that does not exist); and a bias, because range noise moves a point along its ray, that is
  // along the surface and off it at once.
  void tilt_variance(const Surfel& s, float& t1, float& t2) const {
    const float l0 = std::max(s.lambda[0], 1e-6f), a = std::max(s.lambda[2], l0), b = std::max(s.lambda[1], l0);
    const float noise2 = float(cfg_.range_noise * cfg_.range_noise), bias = 0.5f * noise2;
    // l0 / (n - 3) instead of l0 / n: the thickness of a plane fitted to few points comes out too small.
    const float h2 = l0 / std::max(1.f, s.n - 3.f) + float(cfg_.slope_sigma_floor * cfg_.slope_sigma_floor) + std::max(0.f, l0 - noise2);
    t1 = h2 / a + bias * bias / (a * a);
    t2 = h2 / b + bias * bias / (b * b);
  }

  void insert_point(Level& lv, const V3f& p, uint32_t stamp) {
    const int x = ifloor(p.x() * lv.inv), y = ifloor(p.y() * lv.inv), z = ifloor(p.z() * lv.inv);
    const uint64_t key = pack_key(x, y, z);
    int32_t id = lv.index.find(key);
    if (id < 0) {
      if (!lv.free.empty()) {
        id = lv.free.back();
        lv.free.pop_back();
        lv.cells[size_t(id)] = Surfel();
      } else {
        id = int32_t(lv.cells.size());
        lv.cells.emplace_back();
      }
      lv.cells[size_t(id)].key = key;
      lv.cells[size_t(id)].alive = 1;
      lv.index.set(key, id);
    }
    Surfel& s = lv.cells[size_t(id)];
    s.stamp = stamp;
    const float h = float(lv.size);
    const float q[3] = {p.x() - (float(x) + 0.5f) * h, p.y() - (float(y) + 0.5f) * h, p.z() - (float(z) + 0.5f) * h};
    float d[3] = {q[0] - s.mean[0], q[1] - s.mean[1], q[2] - s.mean[2]};

    if (s.n >= float(cfg_.mature_points)) {
      if (!s.planar) return;  // mature clutter: nothing to gain from more samples
      const float r = d[0] * s.normal[0] + d[1] * s.normal[1] + d[2] * s.normal[2];
      const float lim = float(cfg_.contradiction_sigma) *
                        std::sqrt(s.lambda[0] + float(cfg_.plane_sigma_floor * cfg_.plane_sigma_floor));
      if (std::fabs(r) > lim) {
        if (++s.contradictions < cfg_.contradiction_points) return;
        const Surfel old = s;  // the surface has moved: start over from the new evidence
        s = Surfel();
        s.key = old.key;
        s.alive = 1;
        s.stamp = stamp;
        for (int k = 0; k < 3; ++k) d[k] = q[k];
      } else {
        if (s.contradictions) --s.contradictions;
        return;
      }
    }

    const float n1 = s.n + 1.f, w = 1.f / n1, k = s.n * w;
    static constexpr int I[6] = {0, 0, 0, 1, 1, 2}, J[6] = {0, 1, 2, 1, 2, 2};
    for (int c = 0; c < 6; ++c) s.cov[c] = k * (s.cov[c] + w * d[I[c]] * d[J[c]]);
    for (int c = 0; c < 3; ++c) s.mean[c] += w * d[c];
    s.n = n1;
    if (n1 >= float(cfg_.min_points) && n1 >= s.refreshed_at * 1.15f) refresh(s);
  }

  void refresh(Surfel& s) const {
    M3f c;
    c << s.cov[0], s.cov[1], s.cov[2], s.cov[1], s.cov[3], s.cov[4], s.cov[2], s.cov[4], s.cov[5];
    Eigen::SelfAdjointEigenSolver<M3f> es;
    es.computeDirect(c);
    const V3f ev = es.eigenvalues().cwiseMax(0.f);
    for (int k = 0; k < 3; ++k) {
      s.lambda[k] = ev[k];
      s.normal[k] = es.eigenvectors()(k, 0);
      s.e1[k] = es.eigenvectors()(k, 2);
    }
    s.refreshed_at = s.n;
    const float thick = float(cfg_.max_thickness * cfg_.max_thickness);
    const float spread = float(cfg_.min_spread * cfg_.min_spread);
    s.planar = ev[0] < thick && ev[1] > spread && ev[1] > 4.f * ev[0];
  }

  void release(Level& lv, int32_t id) {
    lv.index.erase(lv.cells[size_t(id)].key);
    lv.cells[size_t(id)].alive = 0;
    lv.cells[size_t(id)].planar = 0;
    lv.free.push_back(id);
  }

  SurfelMapConfig cfg_;
  std::vector<Level> levels_;
};

}  // namespace g1rt
