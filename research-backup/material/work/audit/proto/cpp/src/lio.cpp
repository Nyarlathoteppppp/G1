#include "g1rt/lio.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace g1rt {
namespace {
using Clock = std::chrono::steady_clock;
double ms_since(Clock::time_point t) { return std::chrono::duration<double, std::milli>(Clock::now() - t).count(); }

V18 boxminus(const NavState& a, const NavState& b) {
  V18 d;
  d.segment<3>(0) = so3_log(b.R.transpose() * a.R);
  d.segment<3>(3) = a.p - b.p;
  d.segment<3>(6) = a.v - b.v;
  d.segment<3>(9) = a.bg - b.bg;
  d.segment<3>(12) = a.ba - b.ba;
  d.segment<3>(15) = a.g - b.g;
  return d;
}

void boxplus(NavState& x, const V18& d) {
  x.R = renormalize(x.R * so3_exp(d.segment<3>(0)));
  x.p += d.segment<3>(3);
  x.v += d.segment<3>(6);
  x.bg += d.segment<3>(9);
  x.ba += d.segment<3>(12);
  x.g += d.segment<3>(15);
}

M3 rotation_between(const V3& from, const V3& to) {
  return Quat::FromTwoVectors(from.normalized(), to.normalized()).toRotationMatrix();
}
}  // namespace

Lio::Lio(const LioConfig& cfg) : cfg_(cfg), map_(cfg.map) {}

void Lio::add_imu(double t, const V3& gyro, const V3& accel) {
  if (!gyro.allFinite() || !accel.allFinite()) return;
  std::lock_guard<std::mutex> lock(imu_mutex_);
  if (!imu_.empty() && t <= imu_.back().t) return;  // duplicated or reordered sample
  imu_.push_back({t, gyro, accel});
  while (imu_.size() > 4 && imu_.back().t - imu_.front().t > 10.0) imu_.pop_front();
}

bool Lio::initialize(double t) {
  std::vector<ImuSample> s;
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (imu_.empty() || imu_.front().t > t - cfg_.init_time) return false;
    for (const auto& m : imu_)
      if (m.t <= t && m.t >= t - cfg_.init_time) s.push_back(m);
  }
  if (s.size() < 10) return false;
  V3 ma = V3::Zero(), mw = V3::Zero();
  for (const auto& m : s) ma += m.a, mw += m.w;
  ma /= double(s.size());
  mw /= double(s.size());
  double va = 0, vw = 0;
  for (const auto& m : s) va += (m.a - ma).squaredNorm(), vw += (m.w - mw).squaredNorm();
  const bool still = std::sqrt(va / double(s.size())) < 0.35 && std::sqrt(vw / double(s.size())) < 0.03;

  x_ = NavState();
  x_.t = t;
  x_.R = rotation_between(ma, V3::UnitZ());
  {
    const M3 Rb = x_.R * cfg_.T_body_imu.R.transpose();
    const double yaw = std::atan2(Rb(1, 0), Rb(0, 0));
    x_.R = Eigen::AngleAxisd(-yaw, V3::UnitZ()).toRotationMatrix() * x_.R;
    const V3 b = x_.R * (cfg_.T_body_imu.R.transpose() * cfg_.T_body_imu.p);  // from the body origin to the IMU
    x_.p = V3(b.x(), b.y(), 0);
  }
  if (still) x_.bg = mw;
  // Attitude and position of the first pose define the world, so they carry almost no
  // uncertainty; the tilt error lives in the gravity vector instead.
  V18 d;
  d << V3::Constant(1e-6), V3::Constant(1e-8), V3::Constant(still ? 1e-3 : 0.5), V3::Constant(still ? 1e-6 : 4e-4),
      V3::Constant(4e-3), V3(still ? 0.02 : 1.0, still ? 0.02 : 1.0, 1e-3);
  P_ = d.asDiagonal();
  last_imu_ = s.back();
  t_start_ = t;
  initialized_ = true;
  return true;
}

SE3 Lio::node_pose(const Node& a, double t) {
  const double dt = t - a.t;
  return {a.R * so3_exp(a.w * dt), a.p + a.v * dt + 0.5 * dt * dt * a.a};
}

void Lio::propagate(double t_end, std::vector<Node>& path, int& clipped) {
  std::vector<ImuSample> s;
  s.push_back(last_imu_);
  s.back().t = x_.t;
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    for (const auto& m : imu_) {
      if (m.t <= x_.t) continue;
      s.push_back(m);
      if (m.t >= t_end) break;
    }
  }
  if (s.back().t < t_end) {  // IMU data ends early: hold the last sample
    s.push_back(s.back());
    s.back().t = t_end;
  } else if (s.back().t > t_end && s.size() >= 2) {
    const ImuSample& a = s[s.size() - 2];
    ImuSample& b = s.back();
    const double u = (t_end - a.t) / std::max(1e-9, b.t - a.t);
    b.w = a.w + u * (b.w - a.w);
    b.a = a.a + u * (b.a - a.a);
    b.t = t_end;
  }

  path.clear();
  path.reserve(s.size());
  for (size_t i = 0; i + 1 < s.size(); ++i) {
    const double dt = s[i + 1].t - s[i].t;
    if (dt <= 0) continue;
    const V3 w = 0.5 * (s[i].w + s[i + 1].w) - x_.bg;
    const V3 a = 0.5 * (s[i].a + s[i + 1].a) - x_.ba;
    const V3 aw = x_.R * a + x_.g;
    path.push_back({x_.t, x_.R, x_.p, x_.v, w, aw});

    V3 qa = V3::Constant(cfg_.accel_noise * cfg_.accel_noise);
    bool clip = false;
    for (int k = 0; k < 3; ++k)
      if (std::fabs(s[i].a[k]) > cfg_.accel_limit || std::fabs(s[i + 1].a[k]) > cfg_.accel_limit) {
        qa[k] = cfg_.accel_clip_noise * cfg_.accel_clip_noise;
        clip = true;
      }
    clipped += clip;

    const M3 dR = so3_exp(w * dt), Jr = right_jacobian(w * dt), Ra = x_.R * skew(a);
    M18 F = M18::Identity();
    F.block<3, 3>(0, 0) = dR.transpose();
    F.block<3, 3>(0, 9) = -Jr * dt;
    F.block<3, 3>(3, 0) = -0.5 * dt * dt * Ra;
    F.block<3, 3>(3, 6) = M3::Identity() * dt;
    F.block<3, 3>(3, 12) = -0.5 * dt * dt * x_.R;
    F.block<3, 3>(3, 15) = M3::Identity() * (0.5 * dt * dt);
    F.block<3, 3>(6, 0) = -dt * Ra;
    F.block<3, 3>(6, 12) = -dt * x_.R;
    F.block<3, 3>(6, 15) = M3::Identity() * dt;
    P_ = F * P_ * F.transpose();
    const M3 Qa = x_.R * qa.asDiagonal() * x_.R.transpose() * dt;
    P_.block<3, 3>(0, 0) += M3::Identity() * (cfg_.gyro_noise * cfg_.gyro_noise * dt);
    P_.block<3, 3>(6, 6) += Qa;
    P_.block<3, 3>(3, 3) += Qa * (dt * dt / 3.0);
    P_.block<3, 3>(3, 6) += Qa * (dt / 2.0);
    P_.block<3, 3>(6, 3) += Qa * (dt / 2.0);
    P_.block<3, 3>(9, 9) += M3::Identity() * (cfg_.gyro_bias_walk * cfg_.gyro_bias_walk * dt);
    P_.block<3, 3>(12, 12) += M3::Identity() * (cfg_.accel_bias_walk * cfg_.accel_bias_walk * dt);

    x_.p += x_.v * dt + 0.5 * dt * dt * aw;
    x_.v += aw * dt;
    x_.R = renormalize(x_.R * dR);
    x_.t = s[i + 1].t;
  }
  P_ = 0.5 * (P_ + P_.transpose()).eval();
  last_imu_ = s.back();
  if (path.empty()) path.push_back({x_.t, x_.R, x_.p, x_.v, V3::Zero(), V3::Zero()});
}

void Lio::undistort(const std::vector<Node>& path, double t0, const float* xyz, const float* rel_time, size_t n) {
  points_.clear();
  index_.clear();
  points_.reserve(n);
  index_.reserve(n);
  const SE3 T_end_inv = SE3(x_.R, x_.p).inverse();
  const float r2lo = float(cfg_.min_range * cfg_.min_range), r2hi = float(cfg_.max_range * cfg_.max_range);
  const SE3& X = cfg_.T_imu_lidar;

  // Relative motion is tabulated on a fine grid and applied per point. At 0.25 ms spacing the
  // remaining error is below 1 mm even at 3 rad/s and 10 m range.
  const double t_first = path.front().t, t_last = x_.t, step = 2.5e-4;
  const int bins = std::max(1, int((t_last - t_first) / step) + 2);
  std::vector<Eigen::Matrix<float, 3, 4>> table{size_t(bins)};
  size_t k = 0;
  for (int b = 0; b < bins; ++b) {
    const double t = std::min(t_last, t_first + b * step);
    while (k + 1 < path.size() && path[k + 1].t <= t) ++k;
    const SE3 T = cfg_.undistort ? T_end_inv * node_pose(path[k], t) * X : X;
    table[size_t(b)].leftCols<3>() = T.R.cast<float>();
    table[size_t(b)].col(3) = T.p.cast<float>();
  }
  for (size_t i = 0; i < n; ++i) {
    const V3f q(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]);
    const float r2 = q.squaredNorm();
    if (!(r2 > r2lo && r2 < r2hi)) continue;  // also rejects NaN
    const double t = t0 + cfg_.lidar_time_offset + double(rel_time ? rel_time[i] : 0.f);
    const int b = std::clamp(int((t - t_first) / step + 0.5), 0, bins - 1);
    const auto& M = table[size_t(b)];
    const V3f p = M.leftCols<3>() * q + M.col(3);
    if (!cfg_.self_filter.empty()) {
      const V3 u = (X * q.cast<double>());
      bool own = false;
      for (const Box& c : cfg_.self_filter)
        own |= (u.array() >= c.lo.array()).all() && (u.array() <= c.hi.array()).all();
      if (own) continue;
    }
    points_.push_back(p);
    index_.push_back(int32_t(i));
  }
}

void Lio::downsample(const std::vector<V3f>& in, double leaf, size_t limit, std::vector<V3f>& out) {
  struct Acc {
    V3f sum;
    float n;
  };
  static thread_local std::vector<Acc> acc;
  acc.clear();
  FlatHash idx(in.size() / 2 + 16);
  const float inv = float(1.0 / leaf);
  for (const V3f& p : in) {
    const uint64_t k = pack_key(ifloor(p.x() * inv), ifloor(p.y() * inv), ifloor(p.z() * inv));
    const int32_t id = idx.find(k);
    if (id < 0) {
      idx.set(k, int32_t(acc.size()));
      acc.push_back({p, 1.f});
    } else {
      acc[size_t(id)].sum += p;
      acc[size_t(id)].n += 1.f;
    }
  }
  out.clear();
  const size_t stride = limit && acc.size() > limit ? 0 : 1;
  if (stride) {
    out.reserve(acc.size());
    for (const Acc& a : acc) out.push_back(a.sum / a.n);
  } else {
    out.reserve(limit);
    const double s = double(acc.size()) / double(limit);
    for (size_t i = 0; i < limit; ++i) {
      const Acc& a = acc[size_t(double(i) * s)];
      out.push_back(a.sum / a.n);
    }
  }
}

void Lio::insert_map(const std::vector<V3f>& pts_imu, const SE3& T) {
  const M3f R = T.R.cast<float>();
  const V3f t = T.p.cast<float>();
  std::vector<V3f> w(pts_imu.size());
  for (size_t i = 0; i < w.size(); ++i) w[i] = R * pts_imu[i] + t;
  map_.insert(w, scan_, cfg_.threads);
}

bool Lio::level(LioResult& r) {
  // Tangential gravity uncertainty decides when the vertical is known well enough.
  const V3 up = -x_.g.normalized();
  const M3 Pg = P_.block<3, 3>(15, 15);
  const double var = Pg.trace() - up.dot(Pg * up);
  const double el = x_.t - t_start_;
  if (el < cfg_.level_min_time) return false;
  if (std::sqrt(std::max(0.0, var / 2)) > cfg_.level_gravity_sigma && el < cfg_.level_max_time) return false;

  const M3 A = rotation_between(up, V3::UnitZ());
  M18 J = M18::Identity();
  J.block<3, 3>(3, 3) = A;
  J.block<3, 3>(6, 6) = A;
  J.block<3, 3>(15, 15) = A;
  P_ = J * P_ * J.transpose();
  x_.R = renormalize(A * x_.R);
  x_.p = A * x_.p;
  x_.v = A * x_.v;
  x_.g = A * x_.g;
  map_.clear();
  for (auto& [T, pts] : level_buffer_) insert_map(pts, SE3(A * T.R, A * T.p));
  level_buffer_.clear();
  level_buffer_.shrink_to_fit();
  {
    std::lock_guard<std::mutex> lock(history_mutex_);
    for (auto& h : history_) {
      h.T = SE3(A * h.T.R, A * h.T.p);
      h.v = A * h.v;
    }
  }
  levelled_ = true;
  r.just_levelled = true;
  return true;
}

LioResult Lio::process(double t0, double t_end, const float* xyz, const float* rel_time, size_t n) {
  LioResult r;
  const auto start = Clock::now();
  r.points_in = int(n);
  const double t1 = t_end + cfg_.lidar_time_offset;
  r.t = t1;
  if (!initialized_) {
    if (!initialize(t0 + cfg_.lidar_time_offset)) {
      r.ms_total = ms_since(start);
      return r;
    }
  }
  if (t1 <= x_.t) return r;
  ++scan_;

  std::vector<Node> path;
  const V3 v_before = x_.v;
  propagate(t1, path, r.clipped_imu);
  (void)v_before;
  r.ms_propagate = ms_since(start);

  auto mark = Clock::now();
  undistort(path, t0, xyz, rel_time, n);
  r.points_valid = int(points_.size());
  downsample(points_, cfg_.match_leaf, size_t(cfg_.max_match_points), match_);
  downsample(points_, cfg_.map_leaf, 0, insert_);
  r.points_match = int(match_.size());
  r.ms_undistort = ms_since(mark);

  if (vel_sigma_ > 0) {
    Eigen::Matrix<double, 3, 18> C = Eigen::Matrix<double, 3, 18>::Zero();
    const V3 vb = x_.R.transpose() * x_.v;
    C.block<3, 3>(0, 0) = skew(vb);
    C.block<3, 3>(0, 6) = x_.R.transpose();
    const M3 S = C * P_ * C.transpose() + M3::Identity() * vel_sigma_ * vel_sigma_;
    const Eigen::Matrix<double, 18, 3> K = P_ * C.transpose() * S.inverse();
    boxplus(x_, V18(K * (vel_ - vb)));
    const M18 IKC = M18::Identity() - K * C;
    P_ = IKC * P_ * IKC.transpose() + K * K.transpose() * vel_sigma_ * vel_sigma_;
    P_ = 0.5 * (P_ + P_.transpose()).eval();
    vel_sigma_ = -1;
  }
  mark = Clock::now();
  const NavState prior = x_;
  M18 Lambda;
  bool registered = false;
  M6 A_last = M6::Zero(), B_last = M6::Zero();
  if (map_.size() > 0 && match_.size() >= 50) {
    const M18 Pinv = P_.llt().solve(M18::Identity());
    const double sr2 = cfg_.range_noise * cfg_.range_noise, sb2 = cfg_.bearing_noise * cfg_.bearing_noise;
    const V3f origin = cfg_.T_imu_lidar.p.cast<float>();
    const int count = int(match_.size());
    for (int it = 0; it < cfg_.max_iterations; ++it) {
      const double u = cfg_.max_iterations > 1 ? double(it) / double(cfg_.max_iterations - 1) : 1.0;
      const float gate = float(cfg_.gate_initial + u * (cfg_.gate_final - cfg_.gate_initial));
      const M3f R = x_.R.cast<float>();
      const V3f p = x_.p.cast<float>();
      M6 A = M6::Zero(), B = M6::Zero();
      V6 b = V6::Zero();
      double ss = 0, ns = 0, sw = 0;
      int m = 0;
#pragma omp parallel num_threads(cfg_.threads) if (cfg_.threads > 1)
      {
        M6 Al = M6::Zero(), Bl = M6::Zero();
        V6 bl = V6::Zero();
        double ssl = 0, nsl = 0, swl = 0;
        int ml = 0;
#pragma omp for schedule(static) nowait
        for (int i = 0; i < count; ++i) {
          const V3f& q = match_[size_t(i)];
          SurfelMatch s;
          if (!map_.match(R * q + p, gate, s)) continue;
          const V3f nb = R.transpose() * s.normal;  // normal in the body frame
          const V3f ray = q - origin;
          const double range2 = std::max(0.01, double(ray.squaredNorm()));
          const double c = double(nb.dot(ray)), c2 = c * c / range2;
          const double var = c2 * sr2 + (1.0 - c2) * range2 * sb2 + double(s.variance);
          const double z = double(s.distance), nz = std::fabs(z) / std::sqrt(var);
          const double w = (nz <= cfg_.huber ? 1.0 : cfg_.huber / nz) / var * cfg_.information_scale;
          V6 h;
          h.head<3>() = q.cross(nb).cast<double>();
          h.tail<3>() = s.normal.cast<double>();
          Al.noalias() += (w * h) * h.transpose();
          bl.noalias() += (w * z) * h;
          V6 g;
          g.head<3>() = q.cross(V3f(R.transpose() * s.e1)).cast<double>(), g.tail<3>() = s.e1.cast<double>();
          Bl.noalias() += (w * double(s.sn1) * g) * g.transpose();
          g.head<3>() = q.cross(V3f(R.transpose() * s.e2)).cast<double>(), g.tail<3>() = s.e2.cast<double>();
          Bl.noalias() += (w * double(s.sn2) * g) * g.transpose();
          ssl += z * z;
          nsl += std::min(nz * nz, 25.0);
          swl += 1.0;
          ++ml;
        }
#pragma omp critical
        {
          A += Al;
          B += Bl;
          b += bl;
          ss += ssl;
          ns += nsl;
          sw += swl;
          m += ml;
        }
      }
      if (m < 30) break;
      B_last = B, A_last = A;
      {
        const M6 Br = B + M6::Identity() * cfg_.degeneracy_floor;
        const Eigen::LLT<M6> llt(Br);
        const M6 L = llt.matrixL();
        const M6 Li = L.inverse();
        const Eigen::SelfAdjointEigenSolver<M6> ge(Li * A * Li.transpose());
        r.hb = ge.eigenvalues();
        if (cfg_.degeneracy_kappa > 0) {
          const M6 W = L * ge.eigenvectors();
          V6 keep, mu = ge.eigenvalues();
          r.gated = 0;
          for (int k = 0; k < 6; ++k) keep[k] = mu[k] > cfg_.degeneracy_kappa ? 1.0 : 0.0, r.gated += keep[k] == 0.0;
          const V6 y = ge.eigenvectors().transpose() * (Li * b);
          A = W * V6(mu.cwiseProduct(keep)).asDiagonal() * W.transpose();
          b = W * V6(y.cwiseProduct(keep));
        }
      }
      const V18 d = boxminus(x_, prior);
      M18 J = M18::Identity();
      J.block<3, 3>(0, 0) = right_jacobian_inv(d.head<3>());
      const Eigen::Matrix<double, 18, 18> JtP = J.transpose() * Pinv;
      Lambda = JtP * J;
      Lambda.topLeftCorner<6, 6>() += A;
      V18 rhs = -(JtP * d);
      rhs.head<6>() -= b;
      const V18 dx = Lambda.ldlt().solve(rhs);
      if (!dx.allFinite()) break;
      boxplus(x_, dx);
      registered = true;
      r.iterations = it + 1;
      r.matched = m;
      r.residual_rms = std::sqrt(ss / sw);
      r.normalized_rms = std::sqrt(ns / sw);
      if (it >= 1 && dx.head<3>().norm() < 2e-4 && dx.segment<3>(3).norm() < 5e-4) break;
    }
  }
  if (registered) {
    P_ = Lambda.llt().solve(M18::Identity());
    P_ = 0.5 * (P_ + P_.transpose()).eval();
    Eigen::SelfAdjointEigenSolver<M3> es(A_last.block<3, 3>(3, 3));
    r.pseudo = B_last.diagonal().tail<3>();
    r.true_info = Eigen::SelfAdjointEigenSolver<M3>((A_last - B_last).block<3, 3>(3, 3)).eigenvalues();
    for (int k = 0; k < 3; ++k) r.localizability[k] = 1.0 / std::sqrt(std::max(es.eigenvalues()[k], 1e-9));
  }
  r.ms_match = ms_since(mark);

  mark = Clock::now();
  const SE3 T_end(x_.R, x_.p);
  // History: intra-scan motion comes from the IMU; the registration correction is blended in
  // over the scan so that the published trajectory has no steps at scan boundaries.
  {
    const SE3 T_prior(prior.R, prior.p);
    const V3 dth = so3_log(T_prior.R.transpose() * T_end.R), dp = T_end.p - T_prior.p, dv = x_.v - prior.v;
    const double span = std::max(1e-6, x_.t - path.front().t);
    std::lock_guard<std::mutex> lock(history_mutex_);
    for (size_t i = history_.empty() ? 0 : 1; i < path.size(); ++i) {
      const Node& a = path[i];
      const double s = (a.t - path.front().t) / span;
      history_.push_back({a.t, SE3(a.R * so3_exp(s * dth), a.p + s * dp), a.v + s * dv, a.w});
    }
    history_.push_back({x_.t, T_end, x_.v, path.back().w});
    while (history_.size() > 2 && history_.back().t - history_.front().t > cfg_.history_seconds) history_.pop_front();
    published_ = x_;
  }
  insert_map(insert_, T_end);
  if (!levelled_) {
    // A robot that stands still delivers the same view over and over: thin the buffer evenly in time.
    if (level_skip_++ % level_stride_ == 0) level_buffer_.emplace_back(T_end, insert_);
    if (int(level_buffer_.size()) > std::max(4, cfg_.level_scans)) {
      size_t k = 0;
      for (size_t i = 0; i < level_buffer_.size(); i += 2) std::swap(level_buffer_[k++], level_buffer_[i]);
      level_buffer_.resize(k);
      level_stride_ *= 2;
      level_skip_ = 1;
    }
    level(r);
    std::lock_guard<std::mutex> lock(history_mutex_);
    published_ = x_;
  }
  if (cfg_.prune_every > 0 && scan_ % uint32_t(cfg_.prune_every) == 0) map_.prune(x_.p);
  r.ms_map = ms_since(mark);

  r.ok = registered || scan_ == 1;
  r.levelled = levelled_;
  r.T_world_imu = SE3(x_.R, x_.p);
  r.velocity = x_.v;
  r.gyro_bias = x_.bg;
  r.accel_bias = x_.ba;
  r.gravity = x_.g;
  r.pose_cov = P_.topLeftCorner<6, 6>();
  r.map_cells = map_.size();
  r.map_bytes = map_.bytes();
  r.ms_total = ms_since(start);
  return r;
}

bool Lio::state_at(double t, NavState& s, V3& body_rate, double& age) const {
  {
    std::lock_guard<std::mutex> lock(history_mutex_);
    if (history_.empty() || t < history_.front().t) return false;
    age = t - history_.back().t;
    if (age <= 0) {
      auto hi = std::lower_bound(history_.begin(), history_.end(), t, [](const Stamped& a, double v) { return a.t < v; });
      if (hi == history_.begin()) ++hi;
      const auto lo = hi - 1;
      const double u = (t - lo->t) / std::max(1e-9, hi->t - lo->t);
      const SE3 T = interpolate(lo->T, hi->T, u);
      s = published_;
      s.t = t;
      s.R = T.R;
      s.p = T.p;
      s.v = lo->v + u * (hi->v - lo->v);
      body_rate = lo->w + u * (hi->w - lo->w);
      return true;
    }
    s = published_;
    body_rate = history_.back().w;
  }
  // Prediction beyond the last registration with the IMU samples that have arrived since.
  std::vector<ImuSample> m;
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    auto it = std::upper_bound(imu_.begin(), imu_.end(), s.t, [](double v, const ImuSample& a) { return v < a.t; });
    for (; it != imu_.end() && it->t <= t; ++it) m.push_back(*it);
  }
  for (const ImuSample& a : m) {
    const double dt = a.t - s.t;
    body_rate = a.w - s.bg;
    const V3 aw = s.R * (a.a - s.ba) + s.g;
    s.p += s.v * dt + 0.5 * dt * dt * aw;
    s.v += aw * dt;
    s.R = s.R * so3_exp(body_rate * dt);
    s.t = a.t;
  }
  const double rest = t - s.t;
  if (rest > 0) {
    s.p += s.v * rest;
    s.R = s.R * so3_exp(body_rate * rest);
    s.t = t;
  }
  s.R = renormalize(s.R);
  return true;
}

bool Lio::pose_at(double t, SE3& T) const {
  NavState s;
  V3 w;
  double age;
  if (!state_at(t, s, w, age)) return false;
  T = SE3(s.R, s.p);
  return true;
}

void Lio::reset_pose(const SE3& T, double sigma_rot, double sigma_pos) {
  x_.R = renormalize(T.R);
  x_.p = T.p;
  x_.v.setZero();
  P_.topRows<6>().setZero();
  P_.leftCols<6>().setZero();
  P_.block<3, 3>(0, 0) = M3::Identity() * sigma_rot * sigma_rot;
  P_.block<3, 3>(3, 3) = M3::Identity() * sigma_pos * sigma_pos;
  P_.block<3, 3>(6, 6) = M3::Identity() * 0.25;
  std::lock_guard<std::mutex> lock(history_mutex_);
  history_.clear();
  published_ = x_;
}

}  // namespace g1rt
