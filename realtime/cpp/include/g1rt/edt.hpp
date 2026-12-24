// Exact Euclidean distance transform on a 2D grid (Felzenszwalb & Huttenlocher, linear time).
#pragma once
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace g1rt {

// out[i] = distance in cells from cell i to the closest cell with mask != 0. Row-major (h, w).
inline void distance_transform(const uint8_t* mask, int w, int h, std::vector<float>& out) {
  constexpr float kFar = 1e12f;
  const int n = std::max(w, h);
  std::vector<float> f(size_t(n) + 1), d(size_t(n) + 1), z(size_t(n) + 2);
  std::vector<int> v(size_t(n) + 1);
  out.resize(size_t(w) * size_t(h));
  auto pass = [&](int m) {
    int k = 0;
    v[0] = 0;
    z[0] = -kFar;
    z[1] = kFar;
    for (int q = 1; q < m; ++q) {
      float s;
      while (true) {
        const int p = v[size_t(k)];
        s = ((f[size_t(q)] + float(q) * float(q)) - (f[size_t(p)] + float(p) * float(p))) / float(2 * (q - p));
        if (s > z[size_t(k)] || k == 0) break;
        --k;
      }
      if (s <= z[size_t(k)]) s = z[size_t(k)];  // only possible for k == 0
      ++k;
      v[size_t(k)] = q;
      z[size_t(k)] = s;
      z[size_t(k) + 1] = kFar;
    }
    k = 0;
    for (int q = 0; q < m; ++q) {
      while (z[size_t(k) + 1] < float(q)) ++k;
      const float e = float(q - v[size_t(k)]);
      d[size_t(q)] = e * e + f[size_t(v[size_t(k)])];
    }
  };
  bool any = false;
  for (int i = 0; i < w * h; ++i) any |= mask[i] != 0;
  if (!any) {
    out.assign(out.size(), std::numeric_limits<float>::infinity());
    return;
  }
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) f[size_t(x)] = mask[y * w + x] ? 0.f : kFar;
    // A row without obstacles stays "far"; the column pass fills it in.
    bool row = false;
    for (int x = 0; x < w; ++x) row |= mask[y * w + x] != 0;
    if (row) pass(w);
    for (int x = 0; x < w; ++x) out[size_t(y * w + x)] = row ? d[size_t(x)] : kFar;
  }
  for (int x = 0; x < w; ++x) {
    for (int y = 0; y < h; ++y) f[size_t(y)] = out[size_t(y * w + x)];
    pass(h);
    for (int y = 0; y < h; ++y) out[size_t(y * w + x)] = std::sqrt(d[size_t(y)]);
  }
}

}  // namespace g1rt
