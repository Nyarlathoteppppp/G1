// Small SO(3)/SE(3) toolbox used by the whole real-time core.
// Convention: T_a_b maps points from frame b to frame a. Right perturbation R <- R * Exp(dtheta).
#pragma once
#include <Eigen/Core>
#include <Eigen/Dense>
#include <cmath>
#include <cstdint>
#include <vector>

namespace g1rt {

using V3 = Eigen::Vector3d;
using V3f = Eigen::Vector3f;
using M3 = Eigen::Matrix3d;
using M3f = Eigen::Matrix3f;
using Quat = Eigen::Quaterniond;

inline M3 skew(const V3& v) {
  M3 m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

inline M3 so3_exp(const V3& w) {
  const double t2 = w.squaredNorm();
  double a, b;
  if (t2 < 1e-10) {
    a = 1.0 - t2 / 6.0;
    b = 0.5 - t2 / 24.0;
  } else {
    const double t = std::sqrt(t2);
    a = std::sin(t) / t;
    b = (1.0 - std::cos(t)) / t2;
  }
  const M3 k = skew(w);
  return M3::Identity() + a * k + b * k * k;
}

inline V3 so3_log(const M3& r) {
  // Goes through a quaternion, which stays well conditioned close to pi.
  Quat q(r);
  q.normalize();
  if (q.w() < 0) q.coeffs() *= -1.0;
  const double n = q.vec().norm();
  if (n < 1e-9) return 2.0 * q.vec();
  return 2.0 * std::atan2(n, q.w()) / n * q.vec();
}

inline M3 right_jacobian(const V3& w) {
  const double t2 = w.squaredNorm();
  const M3 k = skew(w);
  if (t2 < 1e-10) return M3::Identity() - 0.5 * k + k * k / 6.0;
  const double t = std::sqrt(t2);
  return M3::Identity() - (1.0 - std::cos(t)) / t2 * k + (t - std::sin(t)) / (t2 * t) * k * k;
}

inline M3 right_jacobian_inv(const V3& w) {
  const double t2 = w.squaredNorm();
  const M3 k = skew(w);
  if (t2 < 1e-10) return M3::Identity() + 0.5 * k + k * k / 12.0;
  const double t = std::sqrt(t2);
  const double c = 1.0 / t2 - (1.0 + std::cos(t)) / (2.0 * t * std::sin(t));
  return M3::Identity() + 0.5 * k + c * k * k;
}

inline M3 renormalize(const M3& r) { return Quat(r).normalized().toRotationMatrix(); }

struct SE3 {
  M3 R = M3::Identity();
  V3 p = V3::Zero();
  SE3() = default;
  SE3(const M3& r, const V3& t) : R(r), p(t) {}
  V3 operator*(const V3& x) const { return R * x + p; }
  SE3 operator*(const SE3& o) const { return {R * o.R, R * o.p + p}; }
  SE3 inverse() const { return {R.transpose(), -(R.transpose() * p)}; }
};

// Geodesic interpolation: rotation on SO(3), translation linear.
inline SE3 interpolate(const SE3& a, const SE3& b, double s) {
  return {a.R * so3_exp(s * so3_log(a.R.transpose() * b.R)), a.p + s * (b.p - a.p)};
}

// 21 bits per axis packed in 63 bits. Valid for |index| < 2^20.
inline uint64_t pack_key(int x, int y, int z) {
  constexpr uint64_t m = (1ull << 21) - 1;
  constexpr int o = 1 << 20;
  return ((uint64_t(x + o) & m) << 42) | ((uint64_t(y + o) & m) << 21) | (uint64_t(z + o) & m);
}
inline void unpack_key(uint64_t k, int& x, int& y, int& z) {
  constexpr uint64_t m = (1ull << 21) - 1;
  constexpr int o = 1 << 20;
  x = int((k >> 42) & m) - o;
  y = int((k >> 21) & m) - o;
  z = int(k & m) - o;
}
inline int ifloor(double v) {
  const int i = int(v);
  return i - (v < i);
}

}  // namespace g1rt
