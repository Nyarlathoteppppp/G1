// Camera projection for the three distortion models that matter here.
#pragma once
#include <cmath>

#include "g1rt/math.hpp"

namespace g1rt {

enum class Distortion { kNone = 0, kRadTan = 1, kEquidistant = 2 };

struct Camera {
  Distortion model = Distortion::kNone;
  int width = 0, height = 0;
  float fx = 1, fy = 1, cx = 0, cy = 0;
  float d[5] = {0, 0, 0, 0, 0};
  float max_angle = 1.3f;  // half field of view used for culling [rad]
  // Radial distortion polynomials fold back outside the calibrated field of view; points beyond
  // this normalized radius are rejected instead of being projected to a wrong pixel.
  float max_r2 = 1e9f;

  void finalize() {
    // Half diagonal of the image, in normalized coordinates of an ideal pinhole.
    float worst = 0;
    for (float u : {0.f, float(width)})
      for (float v : {0.f, float(height)}) {
        const float x = (u - cx) / fx, y = (v - cy) / fy, r = std::sqrt(x * x + y * y);
        worst = std::max(worst, r);
      }
    if (model == Distortion::kEquidistant) {
      max_angle = std::min(1.5f, worst * 1.05f);
    } else {
      max_angle = std::min(1.4f, std::atan(worst) * 1.05f + 0.02f);
      const float r = std::tan(max_angle) * 1.1f;
      max_r2 = r * r;
    }
  }

  // Projects a point in the camera frame (RDF, z forward). Returns false when it cannot be imaged.
  bool project(const V3f& p, float& u, float& v) const {
    if (p.z() < 1e-3f) return false;
    const float iz = 1.f / p.z();
    float x = p.x() * iz, y = p.y() * iz;
    const float r2 = x * x + y * y;
    if (model == Distortion::kRadTan) {
      if (r2 > max_r2) return false;
      const float k = 1.f + r2 * (d[0] + r2 * (d[1] + r2 * d[4]));
      const float xd = x * k + 2.f * d[2] * x * y + d[3] * (r2 + 2.f * x * x);
      const float yd = y * k + d[2] * (r2 + 2.f * y * y) + 2.f * d[3] * x * y;
      x = xd, y = yd;
    } else if (model == Distortion::kEquidistant) {
      const float r = std::sqrt(r2);
      if (r > 1e-6f) {
        const float th = std::atan(r);
        if (th > max_angle) return false;
        const float t2 = th * th;
        const float k = th * (1.f + t2 * (d[0] + t2 * (d[1] + t2 * (d[2] + t2 * d[3])))) / r;
        x *= k, y *= k;
      }
    } else if (r2 > max_r2) {
      return false;
    }
    u = fx * x + cx;
    v = fy * y + cy;
    return u >= 0 && v >= 0 && u < float(width) && v < float(height);
  }
};

}  // namespace g1rt
