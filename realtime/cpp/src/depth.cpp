#include "g1rt/depth.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace g1rt {

std::vector<V3f> depth_points(const uint16_t* image, int width, int height, double fx, double fy, double cx, double cy, const DepthConfig& c) {
  if (c.block < 1 || c.block > 64 || !(c.scale > 0) || !(c.share > 0 && c.share < 1)) throw std::invalid_argument("block, scale or share out of range");
  const int b = c.block, need = std::max(1, int(std::ceil(c.share * b * b)));
  std::vector<uint32_t> v;  // depth in the upper half, place in the block below, so that one sort key has both
  std::vector<V3f> out;
  out.reserve(size_t(width / b) * size_t(height / b));
  for (int y0 = 0; y0 + b <= height; y0 += b)
    for (int x0 = 0; x0 + b <= width; x0 += b) {
      v.clear();
      for (int y = 0; y < b; ++y) {
        const uint16_t* row = image + size_t(y0 + y) * size_t(width) + x0;
        for (int x = 0; x < b; ++x)
          if (row[x]) v.push_back(uint32_t(row[x]) << 16 | uint32_t(y * b + x));
      }
      if (int(v.size()) < need) continue;
      const auto k = v.begin() + std::ptrdiff_t(c.share * double(v.size()));
      std::nth_element(v.begin(), k, v.end());
      const uint32_t chosen = *k;
      const double z = double(chosen >> 16) * c.scale;
      if (z < c.min_range || z > c.max_range) continue;
      // Between a thing and its background stereo matching draws a ramp; a depth on it has few others like it.
      const double tol = (c.tolerance + c.relative_tolerance * z) / c.scale;
      int same = 0;
      for (uint32_t a : v) same += std::fabs(double(a >> 16) - double(chosen >> 16)) <= tol;
      if (same < need) continue;
      const int at = int(chosen & 0xffff);
      out.emplace_back(float((x0 + at % b - cx) / fx * z), float((y0 + at / b - cy) / fy * z), float(z));
    }
  return out;
}

}  // namespace g1rt
