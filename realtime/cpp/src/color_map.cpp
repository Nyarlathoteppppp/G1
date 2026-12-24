#include "g1rt/color_map.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

namespace g1rt {
namespace {
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

struct SrgbTable {
  float lin[256 * 4 + 5];
  SrgbTable() {
    for (int i = 0; i < 256 * 4 + 5; ++i) {
      const float s = float(i) / (255.f * 4.f);
      lin[i] = s <= 0.04045f ? s / 12.92f : std::pow((s + 0.055f) / 1.055f, 2.4f);
    }
  }
  float operator()(float v) const {  // v in [0, 255]
    const float x = v * 4.f;
    const int i = int(x);
    return lin[i] + (x - float(i)) * (lin[i + 1] - lin[i]);
  }
};
const SrgbTable kSrgb;

inline float luminance(const float* c) { return 0.2126f * c[0] + 0.7152f * c[1] + 0.0722f * c[2]; }

float median_of(std::vector<float>& v) {
  if (v.empty()) return 0.f;
  const auto m = v.begin() + long(v.size() / 2);
  std::nth_element(v.begin(), m, v.end());
  return *m;
}
}  // namespace

int ColorMap::find_or_create(uint64_t key) {
  int id = index_.find(key);
  if (id >= 0) return id;
  if (!free_.empty()) {
    id = free_.back();
    free_.pop_back();
  } else {
    id = int(blocks_.size());
    blocks_.emplace_back();
  }
  Block& b = blocks_[size_t(id)];
  b.key = key;
  b.alive = true;
  b.version = version_;
  b.v.clear();
  b.index.fill(0);
  index_.set(key, id);
  return id;
}

void ColorMap::release(int id) {
  Block& b = blocks_[size_t(id)];
  index_.erase(b.key);
  voxels_ -= b.v.size();
  b.alive = false;
  b.v.clear();
  b.v.shrink_to_fit();
  free_.push_back(id);
}

V3f ColorMap::origin(uint64_t key) const {
  int x, y, z;
  unpack_key(key, x, y, z);
  const float s = float(block_size());
  return V3f(float(x) * s, float(y) * s, float(z) * s);
}

void ColorMap::insert(const float* xyz, size_t n, uint16_t owner, uint32_t scan) {
  ++version_;
  const float inv = float(1.0 / cfg_.voxel);
  uint64_t last = FlatHash::kEmpty;
  int id = -1;
  V3f o = V3f::Zero();
  for (size_t i = 0; i < n; ++i, xyz += 3) {
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) continue;
    const int x = ifloor(xyz[0] * inv), y = ifloor(xyz[1] * inv), z = ifloor(xyz[2] * inv);
    const uint64_t key = pack_key(x >> 3, y >> 3, z >> 3);
    if (key != last) {
      id = find_or_create(key);
      last = key;
      o = origin(key);
      blocks_[size_t(id)].version = version_;
    }
    Block& b = blocks_[size_t(id)];
    const int local = ((x & 7) << 6) | ((y & 7) << 3) | (z & 7);
    uint16_t& slot = b.index[size_t(local)];
    if (!slot) {
      b.v.emplace_back();
      slot = uint16_t(b.v.size());
      b.v.back().local = uint16_t(local);
      b.v.back().owner = owner;
      ++voxels_;
    }
    ColorVoxel& v = b.v[size_t(slot - 1)];
    // A bounded average keeps the position responsive after a small map correction.
    const float w = 1.f / float(std::min<int>(v.hits, 60) + 1);
    v.p[0] += w * (xyz[0] - o.x() - v.p[0]);
    v.p[1] += w * (xyz[1] - o.y() - v.p[1]);
    v.p[2] += w * (xyz[2] - o.z() - v.p[2]);
    if (v.hits < 65535) ++v.hits;
    v.last_hit = scan;
  }
}

size_t ColorMap::erase_cells(const int32_t* ijk, size_t n, double cell, uint32_t keep_from) {
  ++version_;
  size_t removed = 0;
  const double inv = 1.0 / cfg_.voxel;
  for (size_t i = 0; i < n; ++i, ijk += 3) {
    int lo[3], hi[3];
    for (int k = 0; k < 3; ++k) {
      // Only voxels whose centre lies inside the cell, so that a neighbouring surface survives.
      lo[k] = int(std::ceil(double(ijk[k]) * cell * inv - 0.5 - 1e-6));
      hi[k] = int(std::floor(double(ijk[k] + 1) * cell * inv - 0.5 + 1e-6));
    }
    for (int x = lo[0]; x <= hi[0]; ++x)
      for (int y = lo[1]; y <= hi[1]; ++y)
        for (int z = lo[2]; z <= hi[2]; ++z) {
          const int id = index_.find(pack_key(x >> 3, y >> 3, z >> 3));
          if (id < 0) continue;
          Block& b = blocks_[size_t(id)];
          const int local = ((x & 7) << 6) | ((y & 7) << 3) | (z & 7);
          const uint16_t slot = b.index[size_t(local)];
          if (!slot || b.v[size_t(slot - 1)].last_hit >= keep_from) continue;
          const size_t at = size_t(slot - 1), end = b.v.size() - 1;
          if (at != end) {
            b.v[at] = b.v[end];
            b.index[b.v[at].local] = uint16_t(at + 1);
          }
          b.v.pop_back();
          b.index[size_t(local)] = 0;
          b.version = version_;
          --voxels_;
          ++removed;
          if (b.v.empty()) release(id);
        }
  }
  return removed;
}

FrameStats ColorMap::process(const Frame& f, bool update, std::vector<FrameSample>* out) {
  FrameStats st;
  const auto start = Clock::now();
  const Camera& cam = f.camera;
  const SE3 T_cm = f.T_map_cam.inverse();
  const M3f R = T_cm.R.cast<float>();
  const V3f t = T_cm.p.cast<float>();
  const V3f w = f.omega.cast<float>(), vel = f.velocity.cast<float>();
  const float rmax = float(cfg_.max_color_range), zmin = float(cfg_.min_depth);
  const float half = float(block_size()) * 0.5f, rad = half * 1.7321f;
  const float readout = float(f.readout), exposure = float(f.exposure > 0 ? f.exposure : cfg_.exposure);
  const float fmean = 0.5f * (cam.fx + cam.fy);

  // 1. Cull blocks against range and the viewing cone.
  std::vector<int> cand;
  const V3f c = f.T_map_cam.p.cast<float>();
  const float s = float(block_size());
  auto consider = [&](int id) {
    const Block& b = blocks_[size_t(id)];
    if (!b.alive || b.v.empty()) return;
    const V3f q = R * (origin(b.key) + V3f::Constant(half)) + t;
    const float d = q.norm();
    if (d > rmax + rad) return;
    if (d > 2.f * rad) {
      const float ang = std::acos(std::clamp(q.z() / d, -1.f, 1.f));
      if (ang > cam.max_angle + std::asin(std::min(1.f, rad / d))) return;
    }
    cand.push_back(id);
  };
  // Enumerate the grid around the camera when that is cheaper than visiting every block.
  const int n = int(std::ceil((rmax + rad) / s));
  if (size_t(2 * n + 1) * size_t(2 * n + 1) * size_t(2 * n + 1) < index_.size()) {
    const int bx = ifloor(c.x() / s), by = ifloor(c.y() / s), bz = ifloor(c.z() / s);
    for (int x = bx - n; x <= bx + n; ++x)
      for (int y = by - n; y <= by + n; ++y)
        for (int z = bz - n; z <= bz + n; ++z) {
          const int id = index_.find(pack_key(x, y, z));
          if (id >= 0) consider(id);
        }
  } else {
    for (size_t i = 0; i < blocks_.size(); ++i) consider(int(i));
  }
  st.ms_cull = ms_since(start);

  // 2. Project with rolling-shutter correction and splat into a coarse depth buffer.
  auto mark = Clock::now();
  const int shrink = std::max(1, cfg_.zbuffer_shrink);
  const int zw = cam.width / shrink + 1, zh = cam.height / shrink + 1;
  zbuf_.assign(size_t(zw) * size_t(zh), std::numeric_limits<float>::infinity());
  vis_.clear();
  const float voxel = float(cfg_.voxel), fz = fmean / float(shrink);
  const float st2 = float(cfg_.time_sigma * cfg_.time_sigma) + exposure * exposure / 12.f;
  const float srot2 = float(cfg_.rotation_sigma * cfg_.rotation_sigma);
  const float str2 = float(cfg_.translation_sigma * cfg_.translation_sigma);
  for (int id : cand) {
    const Block& b = blocks_[size_t(id)];
    const V3f o = origin(b.key);
    for (size_t k = 0; k < b.v.size(); ++k) {
      const ColorVoxel& x = b.v[k];
      ++st.candidates;
      V3f p = R * (o + V3f(x.p[0], x.p[1], x.p[2])) + t;
      if (p.z() < zmin || p.squaredNorm() > rmax * rmax) continue;
      float u, v;
      if (!cam.project(p, u, v)) continue;
      const V3f dp = -(w.cross(p) + vel);  // velocity of a static point seen from the camera
      if (readout > 0) {
        for (int it = 0; it < 2; ++it) {
          const V3f q = p + dp * ((v / float(cam.height) - 0.5f) * readout);
          if (q.z() < zmin || !cam.project(q, u, v)) {
            u = -1;
            break;
          }
          if (it == 1) p = q;
        }
        if (u < 0) continue;
      }
      ++st.projected;
      const float iz = 1.f / p.z();
      const int r = std::clamp(int(std::ceil(0.5f * voxel * fz * iz + 0.25f)), 0, 12);
      const int cu = int(u) / shrink, cv = int(v) / shrink;
      for (int a = std::max(0, cv - r + 1); a <= std::min(zh - 1, cv + r - 1); ++a)
        for (int e = std::max(0, cu - r + 1); e <= std::min(zw - 1, cu + r - 1); ++e) {
          float& z = zbuf_[size_t(a) * size_t(zw) + size_t(e)];
          if (p.z() < z) z = p.z();
        }
      if (x.hits < cfg_.min_hits) continue;  // occludes, but is not trusted enough to be coloured
      const float ux = fmean * iz * (dp.x() - p.x() * iz * dp.z()), uy = fmean * iz * (dp.y() - p.y() * iz * dp.z());
      const float sp2 = (ux * ux + uy * uy) * st2 + fmean * fmean * (srot2 + str2 * iz * iz) + 0.25f;
      Visible vv;
      vv.p = p, vv.dp = dp;
      vv.block = id, vv.slot = int(k), vv.u = u, vv.v = v, vv.z = p.z();
      vv.sigma_px = std::sqrt(sp2);
      vv.scale = voxel * fmean * iz;  // voxel footprint in pixels
      vis_.push_back(vv);
    }
  }
  size_t m = 0;
  for (const Visible& a : vis_) {
    const float z = zbuf_[size_t(int(a.v) / shrink) * size_t(zw) + size_t(int(a.u) / shrink)];
    if (a.z > z + float(cfg_.occlusion_margin + cfg_.occlusion_slope * double(a.z))) continue;
    vis_[m++] = a;
  }
  vis_.resize(m);
  st.visible = int(m);
  st.ms_depth = ms_since(mark);

  // 3. Sample the image at the scale of the voxel footprint, estimate the exposure gain, fuse.
  mark = Clock::now();
  constexpr int kLevels = 5;
  pyr_.resize(kLevels);
  std::array<int, kLevels> pw, ph;
  pw[0] = cam.width, ph[0] = cam.height;
  int need = 0;
  for (Visible& a : vis_) need = std::max(need, std::clamp(int(std::log2(std::max(1.f, a.scale * 0.6f))), 0, kLevels - 1));
  for (int l = 1; l <= need; ++l) {
    const uint8_t* src = l == 1 ? f.bgr : pyr_[size_t(l - 1)].data();
    const int stride = l == 1 ? f.stride : pw[size_t(l - 1)] * 3;
    pw[size_t(l)] = pw[size_t(l - 1)] / 2;
    ph[size_t(l)] = ph[size_t(l - 1)] / 2;
    auto& dst = pyr_[size_t(l)];
    dst.resize(size_t(pw[size_t(l)]) * size_t(ph[size_t(l)]) * 3);
    for (int y = 0; y < ph[size_t(l)]; ++y) {
      const uint8_t* __restrict r0 = src + size_t(2 * y) * size_t(stride);
      const uint8_t* __restrict r1 = r0 + stride;
      uint8_t* __restrict d = dst.data() + size_t(y) * size_t(pw[size_t(l)]) * 3;
      const int cols = pw[size_t(l)];
      for (int x = 0; x < cols; ++x)
        for (int k = 0; k < 3; ++k)
          d[3 * x + k] = uint8_t((r0[6 * x + k] + r0[6 * x + 3 + k] + r1[6 * x + k] + r1[6 * x + 3 + k] + 2) >> 2);
    }
  }
  Photometry& photo = photo_[size_t(f.camera_id & 15)];
  const float hx = std::max(cam.cx, float(cam.width) - cam.cx), hy = std::max(cam.cy, float(cam.height) - cam.cy);
  const float irad2 = 1.f / (hx * hx + hy * hy);
  const V3f va = cfg_.vignetting ? V3f(photo.a.cast<float>()) : V3f(V3f::Zero());
  std::vector<float> ratio[3], sig, res;
  size_t kept = 0;
  for (size_t i = 0; i < vis_.size(); ++i) {
    Visible a = vis_[i];
    const int l = std::clamp(int(std::log2(std::max(1.f, a.scale * 0.6f))), 0, need);
    const float k = 1.f / float(1 << l);
    const float x = (a.u + 0.5f) * k - 0.5f, y = (a.v + 0.5f) * k - 0.5f;
    const int xi = ifloor(x), yi = ifloor(y);
    if (xi < 1 || yi < 1 || xi + 2 >= pw[size_t(l)] || yi + 2 >= ph[size_t(l)]) continue;
    const uint8_t* base = l == 0 ? f.bgr : pyr_[size_t(l)].data();
    const int stride = l == 0 ? f.stride : pw[size_t(l)] * 3;
    const uint8_t* q = base + size_t(yi) * size_t(stride) + size_t(xi) * 3;
    const float fx = x - float(xi), fy = y - float(yi);
    float smp[3];
    for (int ch = 0; ch < 3; ++ch) {
      const float top = float(q[ch]) + fx * float(q[ch + 3] - q[ch]);
      const float bot = float(q[ch + stride]) + fx * float(q[ch + stride + 3] - q[ch + stride]);
      smp[2 - ch] = top + fy * (bot - top);
    }
    const uint8_t* g = q + 1;  // green channel as luminance proxy
    const float gx = 0.5f * float(int(g[3]) - int(g[-3]) + int(g[stride + 3]) - int(g[stride - 3])) * 0.5f;
    const float gy = 0.5f * float(int(g[stride]) - int(g[-stride]) + int(g[stride + 3]) - int(g[-stride + 3])) * 0.5f;
    const float du = a.u - cam.cx, dv = a.v - cam.cy;
    a.rho = (du * du + dv * dv) * irad2;
    a.shade = std::exp(std::clamp(a.rho * (va[0] + a.rho * (va[1] + a.rho * va[2])), -2.5f, 0.5f));
    for (int ch = 0; ch < 3; ++ch) a.raw[ch] = kSrgb(smp[ch]), a.obs[ch] = a.raw[ch] / a.shade;
    // Gradient in linear intensity per full-resolution pixel.
    const float slope = (kSrgb(std::min(255.f, smp[1] + 2.f)) - kSrgb(std::max(0.f, smp[1] - 2.f))) * 0.25f / a.shade;
    a.gu = gx * slope * k, a.gv = gy * slope * k;
    a.grad = std::sqrt(a.gu * a.gu + a.gv * a.gv) * fmean / a.z;
    const ColorVoxel& vx = blocks_[size_t(a.block)].v[size_t(a.slot)];
    if (vx.views >= 2) {
      const float lo = luminance(a.raw), lm = luminance(vx.rgb);
      if (lo > 0.01f && lo < 0.85f && lm > 0.01f)
        for (int ch = 0; ch < 3; ++ch)
          if (vx.rgb[ch] > 0.004f && a.obs[ch] > 0.004f) ratio[ch].push_back(std::log(a.obs[ch] / vx.rgb[ch]));
    }
    sig.push_back(a.sigma_px);
    vis_[kept++] = a;
  }
  vis_.resize(kept);
  st.gain_samples = int(ratio[1].size());
  float gain[3] = {1, 1, 1};
  const float known = f.brightness > 0 ? float(std::log(f.brightness)) : 0.f;
  if (cfg_.exposure_compensation) {
    const float leak = float(f.brightness > 0 ? cfg_.gain_leak_known : cfg_.gain_leak);
    for (int ch = 0; ch < 3; ++ch) {
      if (ratio[ch].size() >= 200) {
        const float g = median_of(ratio[ch]);
        gain[ch] = std::exp(std::clamp(g + leak * (known - g), -3.f, 3.f));
      } else {
        gain[ch] = f.brightness > 0 ? float(f.brightness) : photo.gain[ch];
      }
    }
    if (update) std::copy(gain, gain + 3, photo.gain);
  } else if (f.brightness > 0) {
    gain[0] = gain[1] = gain[2] = float(f.brightness);
  }
  std::copy(gain, gain + 3, st.gain);

  // Lens shading: the same surface seen at two image radii gives log(obs / map) = V(rho) - V(rho_map).
  // The per-frame exposure is eliminated by centring, which leaves a 3x3 recursive least squares.
  if (update && cfg_.vignetting && cfg_.exposure_compensation && st.gain_samples >= 500) {
    const float lg = std::log(gain[1]);
    double sw = 0;
    V3 sf = V3::Zero();
    double sy = 0;
    M3 Hf = M3::Zero();
    V3 bf = V3::Zero();
    for (const Visible& a : vis_) {
      const ColorVoxel& x = blocks_[size_t(a.block)].v[size_t(a.slot)];
      if (x.views < 2 || a.raw[1] < 0.01f || a.raw[1] > 0.85f || x.rgb[1] < 0.004f) continue;
      const float e = std::log(a.obs[1] / x.rgb[1]) - lg, ae = std::fabs(e);
      if (ae > 1.f) continue;
      const double w = ae < 0.1f ? 1.0 : 0.1 / double(ae);
      const float r = a.rho, m0 = x.rho;
      const V3 fi(double(r - m0), double(r * r - m0 * m0), double(r * r * r - m0 * m0 * m0));
      const double y = double(e) + fi.dot(photo.a);
      sw += w, sf += w * fi, sy += w * y;
      Hf.noalias() += w * fi * fi.transpose();
      bf += w * y * fi;
    }
    if (sw > 100) {
      constexpr double kKeep = 0.998;  // memory of about 500 frames
      photo.H = kKeep * photo.H + (Hf - sf * sf.transpose() / sw);
      photo.b = kKeep * photo.b + (bf - sf * sy / sw);
      photo.samples = kKeep * photo.samples + sw;
      photo.a = (photo.H + cfg_.vignetting_prior * M3::Identity()).ldlt().solve(photo.b);
    }
  }

  const float sph2 = float(cfg_.photometric_sigma * cfg_.photometric_sigma);
  if (cfg_.calibration_samples > 0) {
    const size_t stride = std::max<size_t>(1, vis_.size() / size_t(cfg_.calibration_samples));
    for (size_t i = (calib_.count > 0 ? size_t(calib_.count) % stride : 0); i < vis_.size(); i += stride) {
      const Visible& a = vis_[i];
      const ColorVoxel& x = blocks_[size_t(a.block)].v[size_t(a.slot)];
      if (x.views < 3 || x.info <= 0) continue;
      const float lo = luminance(a.obs);
      if (luminance(a.raw) > 0.85f || lo < 0.004f) continue;
      const float g2 = a.gu * a.gu + a.gv * a.gv;
      if (g2 < 1e-8f) continue;
      const float r = lo - (0.2126f * gain[0] * x.rgb[0] + 0.7152f * gain[1] * x.rgb[1] + 0.0722f * gain[2] * x.rgb[2]);
      // d(u, v)/dp of the distorted projection, by central differences.
      Eigen::Matrix<float, 1, 3> gp;
      bool ok = true;
      const float h = 2e-3f * a.p.z();
      for (int c3 = 0; c3 < 3 && ok; ++c3) {
        V3f q0 = a.p, q1 = a.p;
        q0[c3] -= h, q1[c3] += h;
        float u0, v0, u1, v1;
        ok = cam.project(q0, u0, v0) && cam.project(q1, u1, v1);
        if (ok) gp[c3] = (a.gu * (u1 - u0) + a.gv * (v1 - v0)) / (2.f * h);
      }
      if (!ok) continue;
      Eigen::Matrix<float, 8, 1> J;
      // p' = Exp(d)^-1 p  ->  dp/dtheta = [p]x, dp/drho = -I.
      J[0] = gp[1] * a.p.z() - gp[2] * a.p.y();
      J[1] = gp[2] * a.p.x() - gp[0] * a.p.z();
      J[2] = gp[0] * a.p.y() - gp[1] * a.p.x();
      J[3] = -gp[0], J[4] = -gp[1], J[5] = -gp[2];
      J[6] = gp.dot(a.dp);
      J[7] = J[6] * (a.v / float(cam.height) - 0.5f);
      const float s2 = sph2 + 0.0025f * lo * lo + g2 * 4.f;
      const float nr = std::fabs(r) / std::sqrt(s2), rob = nr < 1.f ? 1.f : 1.f / nr;
      const double wt = double(rob / s2);
      const Eigen::Matrix<double, 8, 1> Jd = J.cast<double>();
      calib_.H.noalias() += wt * Jd * Jd.transpose();
      calib_.b.noalias() += wt * double(r) * Jd;
      calib_.cost += wt * double(r) * double(r);
      calib_.count += 1;
    }
  }
  if (update) ++version_;
  for (const Visible& a : vis_) {
    Block& b = blocks_[size_t(a.block)];
    ColorVoxel& x = b.v[size_t(a.slot)];
    if (out) {
      FrameSample e;
      e.u = a.u, e.v = a.v, e.depth = a.z, e.sigma_px = a.sigma_px, e.views = x.views;
      for (int ch = 0; ch < 3; ++ch) e.predicted[ch] = x.rgb[ch] * gain[ch] * a.shade, e.observed[ch] = a.raw[ch];
      out->push_back(e);
    }
    float obs[3];
    for (int ch = 0; ch < 3; ++ch) obs[ch] = a.obs[ch] / gain[ch];
    const float lo = luminance(obs), diff = lo - luminance(x.rgb);
    if (x.views) res.push_back(std::fabs(diff));
    if (!update) continue;
    const float lum = luminance(a.raw), slope_m = a.grad / gain[1];
    // Asymmetric averaging tracks the sharpest views of this surface.
    x.grad += (slope_m > x.grad ? 0.5f : 0.05f) * (slope_m - x.grad);
    float var = sph2 + 0.0025f * lo * lo;
    if (cfg_.motion_weighting) {
      const float e = x.grad * a.sigma_px * a.z / fmean;
      var += e * e;
    }
    if (a.raw[0] > 0.93f || a.raw[1] > 0.93f || a.raw[2] > 0.93f || lum < 0.002f) var *= 16.f;  // clipped or black
    float wgt = 1.f / var;
    if (x.views >= 3) {
      const float lim2 = float(cfg_.outlier_sigma * cfg_.outlier_sigma) * (x.var + var);
      if (diff * diff > lim2) wgt *= lim2 / (diff * diff) * 0.25f;
    }
    if (x.views == 0) ++st.first_views;
    if (x.info > 0) x.info = 1.f / (1.f / x.info + float(cfg_.process_variance));
    const float total = x.info + wgt, k = wgt / total;
    for (int ch = 0; ch < 3; ++ch) x.rgb[ch] += k * (obs[ch] - x.rgb[ch]);
    x.var = (1.f - k) * (x.var + (x.views ? k * diff * diff : 0.f));
    x.rho += k * (a.rho - x.rho);
    x.info = total;
    if (x.views < 65535) ++x.views;
    b.version = version_;
    ++st.updated;
  }
  st.sigma_px_median = median_of(sig);
  st.residual_median = median_of(res);
  st.ms_color = ms_since(mark);
  st.ms_total = ms_since(start);
  return st;
}

void ColorMap::merge_voxel(const V3f& p, const ColorVoxel& s) {
  const float inv = float(1.0 / cfg_.voxel);
  const int x = ifloor(p.x() * inv), y = ifloor(p.y() * inv), z = ifloor(p.z() * inv);
  const uint64_t key = pack_key(x >> 3, y >> 3, z >> 3);
  Block& b = blocks_[size_t(find_or_create(key))];
  b.version = version_;
  const V3f q = p - origin(key);
  const int local = ((x & 7) << 6) | ((y & 7) << 3) | (z & 7);
  uint16_t& slot = b.index[size_t(local)];
  if (!slot) {
    b.v.push_back(s);
    slot = uint16_t(b.v.size());
    ColorVoxel& v = b.v.back();
    v.local = uint16_t(local);
    for (int k = 0; k < 3; ++k) v.p[k] = q[k];
    ++voxels_;
    return;
  }
  ColorVoxel& v = b.v[size_t(slot - 1)];
  const float h = float(v.hits) + float(s.hits), a = h > 0 ? float(s.hits) / h : 0.5f;
  for (int k = 0; k < 3; ++k) v.p[k] += a * (q[k] - v.p[k]);
  const float total = v.info + s.info;
  if (total > 0) {
    const float c = s.info / total;
    const float d = luminance(s.rgb) - luminance(v.rgb);
    for (int k = 0; k < 3; ++k) v.rgb[k] += c * (s.rgb[k] - v.rgb[k]);
    v.var = (1.f - c) * v.var + c * s.var + c * (1.f - c) * d * d;
    v.rho += c * (s.rho - v.rho);
    v.info = total;
  }
  v.grad = std::max(v.grad, s.grad);
  v.hits = uint16_t(std::min(65535.f, h));
  v.views = uint16_t(std::min(65535, int(v.views) + int(s.views)));
  if (s.last_hit > v.last_hit) v.last_hit = s.last_hit;
  v.owner = std::max(v.owner, s.owner);
}

void ColorMap::reanchor(const std::vector<SE3>& correction) {
  std::vector<Block> old;
  old.swap(blocks_);
  free_.clear();
  index_.reset(index_.size() * 2 + 64);
  voxels_ = 0;
  ++version_;
  std::vector<std::pair<M3f, V3f>> T;
  T.reserve(correction.size());
  for (const SE3& c : correction) T.emplace_back(c.R.cast<float>(), c.p.cast<float>());
  for (const Block& b : old) {
    if (!b.alive) continue;
    const V3f o = origin(b.key);
    for (const ColorVoxel& v : b.v) {
      V3f p = o + V3f(v.p[0], v.p[1], v.p[2]);
      if (v.owner < T.size()) p = T[v.owner].first * p + T[v.owner].second;
      merge_voxel(p, v);
    }
  }
}

void ColorMap::append(const Block&, const V3f& o, const ColorVoxel& v, Extract& e) {
  for (int k = 0; k < 3; ++k) e.xyz.push_back(o[k] + v.p[k]);
  for (int k = 0; k < 3; ++k) e.rgb.push_back(v.rgb[k]);
  e.info.push_back(v.info);
  e.deviation.push_back(std::sqrt(std::max(0.f, v.var)));
  e.hits.push_back(v.hits);
  e.views.push_back(v.views);
  e.owner.push_back(v.owner);
  e.last_hit.push_back(v.last_hit);
}

void ColorMap::extract(Extract& e, uint64_t since, int min_hits) const {
  for (const Block& b : blocks_) {
    if (!b.alive || b.version <= since) continue;
    const V3f o = origin(b.key);
    for (const ColorVoxel& v : b.v)
      if (v.hits >= min_hits) append(b, o, v, e);
  }
}

std::vector<uint64_t> ColorMap::changed_blocks(uint64_t since) const {
  std::vector<uint64_t> k;
  for (const Block& b : blocks_)
    if (b.alive && b.version > since) k.push_back(b.key);
  return k;
}

void ColorMap::extract_block(uint64_t key, Extract& e, int min_hits) const {
  const int id = index_.find(key);
  if (id < 0) return;
  const Block& b = blocks_[size_t(id)];
  const V3f o = origin(key);
  for (const ColorVoxel& v : b.v)
    if (v.hits >= min_hits) append(b, o, v, e);
}

double ColorMap::first_solid(const V3& eye, const V3& p, double stop_short, int min_hits) const {
  const V3 d = p - eye;
  const double n = d.norm(), inv = 1.0 / cfg_.voxel;
  for (double s = 0.2; s < n - stop_short; s += 0.7 * cfg_.voxel) {
    const V3 q = (eye + d * (s / n)) * inv;
    const int x = ifloor(q.x()), y = ifloor(q.y()), z = ifloor(q.z());
    const int id = index_.find(pack_key(x >> 3, y >> 3, z >> 3));
    if (id < 0) continue;
    const Block& b = blocks_[size_t(id)];
    const uint16_t slot = b.index[size_t(((x & 7) << 6) | ((y & 7) << 3) | (z & 7))];
    if (slot && b.v[size_t(slot - 1)].hits >= min_hits) return s;
  }
  return -1;
}

void ColorMap::load(const float* xyz, const float* rgb, const float* info, const int32_t* hits, const int32_t* views,
                    const int32_t* owner, size_t n) {
  ++version_;
  for (size_t i = 0; i < n; ++i) {
    ColorVoxel v;
    for (int k = 0; k < 3; ++k) v.rgb[k] = rgb[3 * i + size_t(k)];
    v.info = info[i];
    v.hits = uint16_t(std::clamp(hits[i], 0, 65535));
    v.views = uint16_t(std::clamp(views[i], 0, 65535));
    v.owner = uint16_t(std::clamp(owner[i], 0, 65535));
    merge_voxel(V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]), v);
  }
}

void ColorMap::evict(const V3& center, double radius, Extract& e) {
  const V3f c = center.cast<float>();
  const float half = float(block_size()) * 0.5f, r2 = float(radius * radius);
  for (size_t i = 0; i < blocks_.size(); ++i) {
    Block& b = blocks_[i];
    if (!b.alive) continue;
    const V3f o = origin(b.key);
    if ((o + V3f::Constant(half) - c).squaredNorm() <= r2) continue;
    for (const ColorVoxel& v : b.v) append(b, o, v, e);
    release(int(i));
  }
}

size_t ColorMap::bytes() const {
  size_t s = index_.bytes() + blocks_.capacity() * sizeof(Block) + free_.capacity() * sizeof(int);
  for (const Block& b : blocks_) s += b.v.capacity() * sizeof(ColorVoxel);
  return s;
}

size_t ColorMap::colored(int min_views) const {
  size_t n = 0;
  for (const Block& b : blocks_)
    if (b.alive)
      for (const ColorVoxel& v : b.v) n += v.views >= min_views;
  return n;
}

}  // namespace g1rt
