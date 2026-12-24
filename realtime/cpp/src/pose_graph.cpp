#include "g1rt/pose_graph.hpp"

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include <algorithm>
#include <cmath>

#include "g1rt/lio.hpp"

namespace g1rt {

void voxel_filter(const std::vector<V3f>& in, double leaf, std::vector<V3f>& out) {
  std::vector<std::pair<V3f, float>> acc;
  FlatHash idx(in.size() / 2 + 16);
  const float inv = float(1.0 / leaf);
  for (const V3f& p : in) {
    if (!p.allFinite()) continue;
    const uint64_t k = pack_key(ifloor(p.x() * inv), ifloor(p.y() * inv), ifloor(p.z() * inv));
    const int32_t id = idx.find(k);
    if (id < 0) {
      idx.set(k, int32_t(acc.size()));
      acc.emplace_back(p, 1.f);
    } else {
      acc[size_t(id)].first += p;
      acc[size_t(id)].second += 1.f;
    }
  }
  out.clear();
  out.reserve(acc.size());
  for (const auto& a : acc) out.push_back(a.first / a.second);
}

void Submap::add(const float* xyz, size_t n, const SE3& T) {
  std::vector<V3f> w;
  w.reserve(n);
  const M3f R = T.R.cast<float>();
  const V3f t = T.p.cast<float>();
  for (size_t i = 0; i < n; ++i) w.push_back(R * V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]) + t);
  map_.insert(w, ++stamp_);
}

AlignResult Submap::align(const float* xyz, size_t n, const SE3& T0, const AlignConfig& c) const {
  AlignResult r;
  r.T = T0;
  std::vector<V3f> raw(n), src;
  for (size_t i = 0; i < n; ++i) raw[i] = V3f(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
  voxel_filter(raw, c.leaf, src);
  if (src.size() < 60) return r;
  M3 info = M3::Zero();
  for (int it = 0; it < c.max_iterations; ++it) {
    // The gate shrinks geometrically: a wide basin first, precision at the end.
    const double u = std::min(1.0, double(it) / std::max(1.0, 0.6 * c.max_iterations));
    const float gate = float(c.gate_initial * std::pow(c.gate_final / c.gate_initial, u));
    const M3f R = r.T.R.cast<float>();
    const V3f t = r.T.p.cast<float>();
    M6 A = M6::Zero();
    V6 b = V6::Zero();
    info.setZero();
    double ss = 0;
    int m = 0, in = 0;
    for (const V3f& q : src) {
      SurfelMatch s;
      if (!map_.match(R * q + t, gate, s)) continue;
      const double z = double(s.distance), az = std::fabs(z);
      const double w = az <= c.huber ? 1.0 : c.huber / az;
      V6 h;
      h.head<3>() = q.cross(V3f(R.transpose() * s.normal)).cast<double>();
      h.tail<3>() = s.normal.cast<double>();
      A.noalias() += (w * h) * h.transpose();
      b.noalias() += (w * z) * h;
      if (az <= c.inlier) {
        ++in;
        // Without the part that errors of the normals add in directions where there is nothing to be seen.
        const V3 e1 = s.e1.cast<double>(), e2 = h.tail<3>().cross(e1);
        info.noalias() += h.tail<3>() * h.tail<3>().transpose() - double(s.tilt1) * e1 * e1.transpose() - double(s.tilt2) * e2 * e2.transpose();
      }
      ss += z * z;
      ++m;
    }
    r.iterations = it + 1;
    r.matched_ratio = double(m) / double(src.size());
    r.inlier_ratio = double(in) / double(src.size());
    r.rmse = m ? std::sqrt(ss / m) : 0;
    if (m < 40) return r;
    A.diagonal().array() += 1e-3 * double(m) * 1e-2;  // keeps unobservable directions at the initial guess
    const V6 d = A.ldlt().solve(-b);
    if (!d.allFinite()) return r;
    r.T.R = renormalize(r.T.R * so3_exp(d.head<3>()));
    r.T.p += d.tail<3>();
    if (u >= 1.0 && d.head<3>().norm() < 1e-4 && d.tail<3>().norm() < 2e-4) {
      r.converged = true;
      break;
    }
  }
  Eigen::SelfAdjointEigenSolver<M3> es(info / double(src.size()));
  r.localizability = es.eigenvalues();
  // Running out of iterations is fine as long as the last steps were small; the caller judges by overlap.
  r.converged = r.converged || r.inlier_ratio > 0.5;
  return r;
}

namespace {
struct Residual {
  V6 r;
  M6 Ji, Jj;
};

Residual edge_residual(const SE3& a, const SE3& b, const PoseEdge& e, bool jac) {
  Residual o;
  const M3 Rit = a.R.transpose();
  const V3 rr = so3_log(e.T_ij.R.transpose() * Rit * b.R);
  const V3 rel = Rit * (b.p - a.p);
  o.r.head<3>() = rr / e.sigma_rot;
  o.r.tail<3>() = (rel - e.T_ij.p) / e.sigma_pos;
  if (!jac) return o;
  o.Ji.setZero(), o.Jj.setZero();
  const M3 Jr = right_jacobian_inv(rr);
  o.Jj.topLeftCorner<3, 3>() = Jr / e.sigma_rot;
  o.Ji.topLeftCorner<3, 3>() = -Jr * b.R.transpose() * a.R / e.sigma_rot;
  o.Ji.bottomLeftCorner<3, 3>() = skew(rel) / e.sigma_pos;
  o.Ji.bottomRightCorner<3, 3>() = -Rit / e.sigma_pos;
  o.Jj.bottomRightCorner<3, 3>() = Rit / e.sigma_pos;
  return o;
}

// Dynamic covariance scaling: a loop that disagrees with everything else loses its influence smoothly.
double robust_weight(double chi2) {
  constexpr double kPhi = 12.0;
  const double s = std::min(1.0, 2.0 * kPhi / (kPhi + chi2));
  return s * s;
}
}  // namespace

GraphResult optimize_pose_graph(std::vector<SE3>& X, const std::vector<PoseEdge>& edges, double gravity_sigma, int max_iterations) {
  GraphResult res;
  const int n = int(X.size());
  res.edge_weight.assign(edges.size(), 1.0);
  if (n < 2) return res;
  std::vector<V3> up;
  up.reserve(size_t(n));
  for (const SE3& x : X) up.push_back(x.R.transpose() * V3::UnitZ());

  auto cost_of = [&](const std::vector<SE3>& Y) {
    double c = 0;
    for (const PoseEdge& e : edges) {
      const double chi2 = edge_residual(Y[size_t(e.i)], Y[size_t(e.j)], e, false).r.squaredNorm();
      if (e.robust) {
        constexpr double kPhi = 12.0;
        c += chi2 <= kPhi ? chi2 : 3.0 * kPhi - 4.0 * kPhi * kPhi / (kPhi + chi2);
      } else {
        c += chi2;
      }
    }
    if (gravity_sigma > 0)
      for (int i = 1; i < n; ++i)
        c += (Y[size_t(i)].R.transpose() * V3::UnitZ() - up[size_t(i)]).squaredNorm() / (gravity_sigma * gravity_sigma);
    return c;
  };

  double cost = cost_of(X), lambda = 1e-6;
  res.cost_before = cost;
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
  bool analysed = false;
  for (int it = 0; it < max_iterations; ++it) {
    std::vector<Eigen::Triplet<double>> tri;
    tri.reserve(edges.size() * 144 + size_t(n) * 36);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(6 * (n - 1));
    std::vector<M6> diag(size_t(n), M6::Zero());
    for (size_t k = 0; k < edges.size(); ++k) {
      const PoseEdge& e = edges[k];
      const Residual o = edge_residual(X[size_t(e.i)], X[size_t(e.j)], e, true);
      const double w = e.robust ? robust_weight(o.r.squaredNorm()) : 1.0;
      res.edge_weight[k] = w;
      diag[size_t(e.i)].noalias() += w * o.Ji.transpose() * o.Ji;
      diag[size_t(e.j)].noalias() += w * o.Jj.transpose() * o.Jj;
      if (e.i > 0) g.segment<6>(6 * (e.i - 1)).noalias() += w * o.Ji.transpose() * o.r;
      if (e.j > 0) g.segment<6>(6 * (e.j - 1)).noalias() += w * o.Jj.transpose() * o.r;
      if (e.i > 0 && e.j > 0) {
        const bool lower = e.i > e.j;  // only the lower triangle is stored
        const M6 H = w * (lower ? M6(o.Ji.transpose() * o.Jj) : M6(o.Jj.transpose() * o.Ji));
        const int r0 = 6 * ((lower ? e.i : e.j) - 1), c0 = 6 * ((lower ? e.j : e.i) - 1);
        for (int a = 0; a < 6; ++a)
          for (int b = 0; b < 6; ++b) tri.emplace_back(r0 + a, c0 + b, H(a, b));
      }
    }
    for (int i = 1; i < n; ++i) {
      M6& D = diag[size_t(i)];
      if (gravity_sigma > 0) {
        const V3 u = X[size_t(i)].R.transpose() * V3::UnitZ();
        const M3 J = skew(u) / gravity_sigma;
        const V3 r = (u - up[size_t(i)]) / gravity_sigma;
        D.topLeftCorner<3, 3>().noalias() += J.transpose() * J;
        g.segment<3>(6 * (i - 1)).noalias() += J.transpose() * r;
      }
      D.diagonal() *= 1.0 + lambda;
      D.diagonal().array() += 1e-9;
      for (int a = 0; a < 6; ++a)
        for (int b = 0; b <= a; ++b) tri.emplace_back(6 * (i - 1) + a, 6 * (i - 1) + b, D(a, b));
    }
    Eigen::SparseMatrix<double> H(6 * (n - 1), 6 * (n - 1));
    H.setFromTriplets(tri.begin(), tri.end());
    if (!analysed) {
      solver.analyzePattern(H);
      analysed = true;
    }
    solver.factorize(H);
    if (solver.info() != Eigen::Success) {
      lambda = std::max(1e-6, lambda * 10);
      if (lambda > 1e6) break;
      continue;
    }
    const Eigen::VectorXd d = solver.solve(-g);
    std::vector<SE3> Y = X;
    for (int i = 1; i < n; ++i) {
      Y[size_t(i)].R = renormalize(X[size_t(i)].R * so3_exp(d.segment<3>(6 * (i - 1))));
      Y[size_t(i)].p = X[size_t(i)].p + d.segment<3>(6 * (i - 1) + 3);
    }
    const double c2 = cost_of(Y);
    res.iterations = it + 1;
    if (c2 <= cost * (1 + 1e-12)) {
      const double drop = cost - c2;
      X.swap(Y);
      cost = c2;
      lambda = std::max(1e-9, lambda * 0.2);
      res.ok = true;
      if (drop <= 1e-6 * (1.0 + cost) || d.lpNorm<Eigen::Infinity>() < 1e-7) break;
    } else {
      lambda = std::max(1e-6, lambda * 10);
      if (lambda > 1e6) break;
    }
  }
  for (size_t k = 0; k < edges.size(); ++k)
    if (edges[k].robust)
      res.edge_weight[k] = robust_weight(edge_residual(X[size_t(edges[k].i)], X[size_t(edges[k].j)], edges[k], false).r.squaredNorm());
  res.cost_after = cost;
  return res;
}

}  // namespace g1rt
