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

struct Normal {  // sums over all correspondences
  M6 A = M6::Zero(), N = M6::Zero();
  V6 b = V6::Zero(), kept = V6::Zero();
  double ss = 0, ns = 0;
  int m = 0;
  std::vector<std::array<float, 9>> rows;
  Normal& operator+=(const Normal& o) {
    rows.insert(rows.end(), o.rows.begin(), o.rows.end());
    A += o.A, N += o.N, b += o.b, kept += o.kept, ss += o.ss, ns += o.ns, m += o.m;
    return *this;
  }
};

struct Weak {  // pose directions v whose measured information could be noise; u is the dual basis
  int count = 0;
  M6 v = M6::Zero(), u = M6::Zero();
};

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

void Lio::add_velocity(double t, const V3& v, double sigma) {
  if (!v.allFinite() || !(sigma > 0)) return;
  std::lock_guard<std::mutex> lock(imu_mutex_);
  velocity_.push_back({t, sigma, v});
  while (velocity_.back().t - velocity_.front().t > 2.0) velocity_.pop_front();
}

void Lio::update_velocity() {
  VelocitySample z{0, 0, V3::Zero()};
  {
    std::lock_guard<std::mutex> lock(imu_mutex_);
    if (cfg_.standstill_sigma > 0) {
      // A walking robot never keeps its IMU this quiet. A robot that glides (lift, cart) might; the test
      // on the innovation below keeps such a sample from doing harm.
      V3 mw = V3::Zero(), ma = V3::Zero();
      double sw = 0, sa = 0;
      int n = 0;
      for (auto it = imu_.rbegin(); it != imu_.rend() && it->t > x_.t - 0.25; ++it)
        if (it->t <= x_.t) mw += it->w, ma += it->a, sw += it->w.squaredNorm(), sa += it->a.squaredNorm(), ++n;
      if (n >= 20) {
        mw /= n, ma /= n;
        const double vw = sw / n - mw.squaredNorm(), va = sa / n - ma.squaredNorm();
        if (vw < 0.015 * 0.015 && va < 0.12 * 0.12 && (mw - x_.bg).norm() < 0.02) z = {x_.t, cfg_.standstill_sigma, V3::Zero()};
      }
    }
    double best = z.sigma > 0 ? 0.0 : 0.05;
    for (const auto& s : velocity_)
      if (std::fabs(s.t - x_.t) < best) best = std::fabs(s.t - x_.t), z = s;
  }
  heard_ = z;
  if (!(z.sigma > 0)) return;
  const V3 predicted = x_.R.transpose() * x_.v, r = z.v - predicted;
  Eigen::Matrix<double, 3, 18> H = Eigen::Matrix<double, 3, 18>::Zero();
  H.block<3, 3>(0, 0) = skew(predicted);
  H.block<3, 3>(0, 6) = x_.R.transpose();
  const Eigen::Matrix<double, 18, 3> PHt = P_ * H.transpose();
  M3 S = H * PHt;
  // A foot that slips produces an outlier: widen the noise until the sample is plausible.
  double var = z.sigma * z.sigma;
  const double chi2 = r.dot((S + M3::Identity() * var).ldlt().solve(r));
  if (chi2 > 11.3) var *= chi2 / 11.3;
  S.diagonal().array() += var;
  const Eigen::Matrix<double, 18, 3> K = S.ldlt().solve(PHt.transpose()).transpose();
  boxplus(x_, K * r);
  const M18 A = M18::Identity() - K * H;
  P_ = A * P_ * A.transpose() + var * K * K.transpose();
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
  x_.bg = still ? mw : cfg_.gyro_bias;
  x_.ba = cfg_.accel_bias;
  x_.R = rotation_between(x_.R * (ma - x_.ba), V3::UnitZ()) * x_.R;
  // Attitude and position of the first pose define the world, so they carry almost no
  // uncertainty; the tilt error lives in the gravity vector instead.
  V18 d;
  d << V3::Constant(1e-6), V3::Constant(1e-8), V3::Constant(still ? 1e-3 : 0.5), V3::Constant(still ? 1e-6 : 4e-4),
      V3::Constant(cfg_.accel_bias_sigma * cfg_.accel_bias_sigma), V3(still ? 0.02 : 1.0, still ? 0.02 : 1.0, 1e-3);
  P_ = d.asDiagonal();
  if (still) {
    // Standing still, gravity and bias add up to the measured force. Their sum is known far better than either:
    // a bias error is an equal and opposite gravity error, and the bias along the vertical is what exceeds 1 g.
    const V3 up = V3::UnitZ();
    const M3 H = M3::Identity() - up * up.transpose();
    x_.ba += x_.R.transpose() * up * (up.dot(x_.R * (ma - x_.ba)) - x_.g.norm());
    const double sb2 = cfg_.accel_bias_sigma * cfg_.accel_bias_sigma, sn2 = 0.01 * 0.01;
    const M3 B = x_.R.transpose() * (sb2 * H + sn2 * up * up.transpose()) * x_.R;
    P_.block<3, 3>(12, 12) = B;
    P_.block<3, 3>(15, 15) = sb2 * H + sn2 * H + 1e-6 * up * up.transpose();
    P_.block<3, 3>(15, 12) = -H * x_.R * B;
    P_.block<3, 3>(12, 15) = P_.block<3, 3>(15, 12).transpose();
  }
  last_imu_ = s.back();
  t_start_ = t;
  initialized_ = true;
  return true;
}

SE3 Lio::node_pose(const Node& a, double t) {
  const double dt = t - a.t;
  return {a.R * so3_exp(a.w * dt), a.p + a.v * dt + 0.5 * dt * dt * a.a};
}

// Crosses a hole in the IMU stream. Holding the last sample would integrate one phase of the gait into metres and tens of
// degrees. The robot is taken to go on as it did on average during the last second: upright, turning and moving at the same rate.
void Lio::bridge(double t_end, double t_scan, std::vector<Node>& path) {
  const double dt = t_end - x_.t;
  const V3 forward = cfg_.T_body_imu.R.transpose().col(0);       // body axes as seen by the IMU
  auto heading = [&](const M3& R) {
    const V3 f = R * forward;
    return std::atan2(f.y(), f.x());
  };
  auto turn = [](double a) -> M3 { return Eigen::AngleAxisd(a, V3::UnitZ()).toRotationMatrix(); };
  V3 up = V3::Zero(), v = V3::Zero();
  double rate = 0, n = 0;
  {
    std::lock_guard<std::mutex> lock(history_mutex_);
    for (auto it = history_.rbegin(); it != history_.rend() && it->t > x_.t - 1.0; ++it) {
      up += it->T.R.transpose().col(2), v += turn(-heading(it->T.R)) * it->v, rate += (it->T.R * it->w).z(), n += 1;
    }
  }
  const M3 R0 = x_.R;
  const V3 p0 = x_.p, now = R0.transpose().col(2);
  if (n > 0 && up.norm() > 0.5 * n)
    up.normalize(), v /= n, rate /= n;
  else
    up = now, v = turn(-heading(R0)) * x_.v, rate = 0;
  const double h = heading(R0);
  x_.R = renormalize(turn(rate * dt) * R0 * rotation_between(up, now));
  x_.p += dt * (turn(h + 0.5 * rate * dt) * v);
  x_.v = turn(h + rate * dt) * v;
  path.push_back({x_.t, R0, p0, (x_.p - p0) / dt, so3_log(R0.transpose() * x_.R) / dt, V3::Zero()});
  x_.t = t_end;

  // Standard deviations of what a walking robot does meanwhile: it sways, and it may stop, start or turn. Until a scan has been
  // registered again, several holes add up to the variance of a single long one, not to that of a random walk.
  const double sway = 0.08, lift = 0.02 + 0.05 * dt, speed = 0.35, before = bridged_;
  auto added = [&](double a, double b) { return std::pow(a + b * (before + dt), 2) - (before > 0 ? std::pow(a + b * before, 2) : 0.0); };
  const double bend = added(0.05, 0.3), way = added(0.02, 0.3);
  bridged_ += dt;
  const V3 q(sway * sway, sway * sway, bend), s(way, way, lift * lift);
  P_.block<3, 3>(0, 0) += x_.R.transpose() * q.asDiagonal() * x_.R;
  P_.block<3, 3>(3, 3) += M3(s.asDiagonal());
  P_.middleRows<3>(6).setZero();
  P_.middleCols<3>(6).setZero();
  P_.block<3, 3>(6, 6) = M3::Identity() * speed * speed;
  hole_ += dt;
  blind_ += std::max(0.0, t_end - std::max(t_scan, t_end - dt));
}

// The prediction across a hole may be too far off for the registration to converge. Tries headings and positions around it,
// as far as the covariance allows, and continues from where the scan fits the map best.
void Lio::search() {
  if (map_.size() == 0 || match_.size() < 50) return;
  const double bend = std::min(1.5, 2.5 * std::sqrt((x_.R * P_.block<3, 3>(0, 0) * x_.R.transpose())(2, 2)));
  const double way = std::min(1.8, 2.5 * std::sqrt(std::max(P_(3, 3), P_(4, 4))));
  auto fit = [&](const SE3& T, float gate, size_t step) {
    const M3f R = T.R.cast<float>();
    const V3f p = T.p.cast<float>();
    double sum = 0, n = 0;
    SurfelMatch m;
    for (size_t i = 0; i < match_.size(); i += step, n += 1)
      if (map_.match(R * match_[i] + p, gate, m)) sum += 1.0 - double(m.distance * m.distance) / double(gate * gate);
    return sum / n;
  };
  const SE3 T0(x_.R, x_.p);
  auto refine = [&](SE3& T) {
    for (int it = 0; it < 9; ++it) {
      const float gate = it < 3 ? 0.5f : it < 6 ? 0.3f : 0.15f;
      const M3f R = T.R.cast<float>();
      const V3f p = T.p.cast<float>();
      M6 A = M6::Zero();
      V6 b = V6::Zero();
      A.diagonal() << V3::Constant(1.0 / (bend * bend)), V3::Constant(1.0 / (way * way));
      b << A(0, 0) * so3_log(T0.R.transpose() * T.R), A(3, 3) * (T.p - T0.p);
      SurfelMatch m;
      for (size_t i = 0; i < match_.size(); i += 3) {
        const V3f& q = match_[i];
        if (!map_.match(R * q + p, gate, m)) continue;
        V6 h;
        h << q.cross(R.transpose() * m.normal).cast<double>(), m.normal.cast<double>();
        const double z = double(m.distance), w = 100.0 * std::min(1.0, 0.05 / std::max(1e-9, std::fabs(z)));
        A.noalias() += (w * h) * h.transpose();
        b.noalias() += (w * z) * h;
      }
      const V6 d = A.ldlt().solve(-b);
      if (!d.allFinite()) return;
      T.R = renormalize(T.R * so3_exp(d.head<3>()));
      T.p += d.tail<3>();
    }
  };
  struct Start {
    SE3 T;
    double score, turn;
  };
  std::vector<Start> starts;
  const int nh = int(std::ceil(bend / 0.1)), np = int(std::ceil(way / 0.3));
  for (int h = -nh; h <= nh; ++h)
    for (int i = -np; i <= np; ++i)
      for (int j = -np; j <= np; ++j)
        if (i * i + j * j <= np * np)
          starts.push_back({SE3(Eigen::AngleAxisd(0.1 * h, V3::UnitZ()).toRotationMatrix() * T0.R, T0.p + 0.3 * V3(i, j, 0)), 0, 0.1 * h});
  const size_t step = std::max<size_t>(1, match_.size() / std::clamp<size_t>(450000 / starts.size(), 120, 300));     // bounds the time to about 0.1 s
  for (Start& s : starts) s.score = fit(s.T, 0.5f, step);
  std::sort(starts.begin(), starts.end(), [](const Start& a, const Start& b) { return a.score > b.score; });
  SE3 best = T0;
  refine(best);
  double top = fit(best, 0.1f, 1);
  std::vector<Start> tried;
  for (const Start& s : starts) {
    if (tried.size() >= 6) break;
    bool near = false;
    for (const Start& u : tried) near |= std::fabs(u.turn - s.turn) < 0.15 && (u.T.p - s.T.p).norm() < 0.35;
    if (near) continue;
    tried.push_back(s);
    SE3 T = s.T;
    refine(T);
    const double f = fit(T, 0.1f, 1);
    if (f > top + 0.02) best = T, top = f;       // the prediction is kept where the map cannot tell the difference
  }
  x_.v = best.R * T0.R.transpose() * x_.v;
  x_.R = best.R;
  x_.p = best.p;
}

void Lio::propagate(double t_scan, double t_end, std::vector<Node>& path, int& clipped, double& gap) {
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
  hole_ = blind_ = 0;
  gap = t_end - s.back().t;
  for (size_t i = 0; i + 1 < s.size(); ++i) gap = std::max(gap, s[i + 1].t - s[i].t);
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
    if (dt > cfg_.max_imu_hold && levelled_) {
      bridge(s[i + 1].t, t_scan, path);
      continue;
    }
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

// A scan that cannot see a direction must not make the filter more certain about it. What remains of the map
// noise in the other directions does exactly that, a little with every scan, through the correlations. This
// takes the information about C x back out: its mean and covariance return to their values before the scan,
// everything else stays as measured.
void Lio::forget(const M18& P_before, const NavState& before, const Eigen::MatrixXd& C) {
  const Eigen::MatrixXd prior = C * P_before * C.transpose(), post = C * P_ * C.transpose();
  const Eigen::MatrixXd L = post.ldlt().solve(C * P_).transpose();
  if (!L.allFinite()) return;
  const V18 undo = -L * (C * boxminus(x_, before));
  P_ += L * (prior - post) * L.transpose();
  P_ = 0.5 * (P_ + P_.transpose()).eval();
  boxplus(x_, undo);
}

// Does the scan fit worse when it is moved along v? The gradient of the matching cost cannot tell: normals are noisy, and
// steps in a wall (door frames) do not show up in the normals at all. So the scan is really moved, and the cost has to
// rise on both sides by more than chance explains, and not only because of one object, which may be moving itself.
Lio::Profile Lio::slide(const V6& v) const {
  constexpr int H = 4, S = 8;
  const double sr2 = cfg_.range_noise * cfg_.range_noise, sb2 = cfg_.bearing_noise * cfg_.bearing_noise, h = cfg_.profile_step;
  const float gate = float(cfg_.gate_final);
  const float lost = float(cfg_.huber * (5.0 - 0.5 * cfg_.huber));      // a point without a plane costs as much as one 5 sigma away
  const V3f origin = cfg_.T_imu_lidar.p.cast<float>();
  // Cost of a point at a pose; with N, also the normal equations of the pose (rotation on the right, translation in the world).
  struct Normal { M6 H = M6::Zero(); V6 g = V6::Zero(); };
  auto cost = [&](const V3f& q, const M3f& R, const V3f& p, Normal& N) {
    SurfelMatch s;
    if (!map_.match(R * q + p, gate, s, true)) return lost;
    const V3f ray = q - origin, nb = R.transpose() * s.normal;
    const double range2 = std::max(0.01, double(ray.squaredNorm())), c = double(nb.dot(ray)), c2 = c * c / range2;
    const double sd = std::sqrt(c2 * sr2 + (1.0 - c2) * range2 * sb2 + double(s.variance)), nz = double(s.distance) / sd, a = std::fabs(nz);
    if (a >= 5.0) return lost;
    V6 J;
    J << q.cross(nb).cast<double>() / sd, s.normal.cast<double>() / sd;
    const double w = a <= cfg_.huber ? 1.0 : cfg_.huber / a;
    N.H.selfadjointView<Eigen::Upper>().rankUpdate(J, w), N.g += w * nz * J;
    return float(a <= cfg_.huber ? 0.5 * nz * nz : cfg_.huber * (a - 0.5 * cfg_.huber));
  };
  static thread_local std::vector<float> here;
  static thread_local std::vector<uint8_t> sector;
  here.resize(match_.size()), sector.resize(match_.size());
  const M3f R0 = x_.R.cast<float>();
  const V3f p0 = x_.p.cast<float>();
  const V3f turn = v.head<3>().cast<float>(), move = v.tail<3>().cast<float>();
  // Shifting along v alone would also show every small error of the map in the other directions as a rise. So they are
  // fitted again at each shift: the cost falls by half g' H^-1 g within the space across v.
  Eigen::Matrix<double, 6, 5> across;
  {
    M6 q = M6::Identity();
    q.col(0) = v;
    across = Eigen::HouseholderQR<M6>(q).householderQ() * M6::Identity().rightCols<5>();
  }
  struct Sum { double cost = 0; Normal n; };
  auto settled = [&](const Sum& s) {
    const M6 full = s.n.H.selfadjointView<Eigen::Upper>();
    Eigen::Matrix<double, 5, 5> H5 = across.transpose() * full * across;
    H5.diagonal().array() += 1e-3 * H5.trace() / 5 + 1e-9;
    const Eigen::Matrix<double, 5, 1> g5 = across.transpose() * s.n.g;
    return s.cost - 0.5 * g5.dot(H5.ldlt().solve(g5));
  };
  std::array<Sum, S> base{};
  const float enough = float(cfg_.profile_known);
  for (size_t i = 0; i < match_.size(); ++i) {
    // A shifted point only speaks against the shift where the map is complete. At its edge, and between the rings that a
    // standing robot draws on the floor, it finds nothing because nothing has been mapped there yet.
    const V3f rd = R0 * match_[i], w = rd + p0, s = (R0 * turn.cross(match_[i]) + move) * float(H * h);
    sector[i] = uint8_t(std::min(S - 1, int((std::atan2(rd.y(), rd.x()) + float(M_PI)) * float(S / (2 * M_PI)))));
    Sum& b = base[sector[i]];
    here[i] = map_.known(w + s, enough) && map_.known(w - s, enough) ? cost(match_[i], R0, p0, b.n) : -1.f;
    if (here[i] >= 0) b.cost += double(here[i]);
  }
  Profile r;
  double C[2 * H + 1] = {};
  auto evaluate = [&](int j, double& rise, double& spread) {
    const double a = j * h;
    const M3f R = (x_.R * so3_exp(a * v.head<3>())).cast<float>();
    const V3f p = (x_.p + a * v.tail<3>()).cast<float>();
    std::array<Sum, S> part{};
    double sq = 1e-9;
    for (size_t i = 0; i < match_.size(); ++i) {
      if (here[i] < 0) continue;
      Sum& b = part[sector[i]];
      const float c = cost(match_[i], R, p, b.n);
      b.cost += double(c), sq += double(c - here[i]) * double(c - here[i]);
    }
    // All sectors, and then without the two that speak most for a rise.
    std::array<std::pair<double, int>, S> order;
    for (int k = 0; k < S; ++k) order[size_t(k)] = {base[size_t(k)].cost - part[size_t(k)].cost, k};
    std::sort(order.begin(), order.end());
    auto total = [&](int skip) {
      Sum now, then;
      for (int k = skip; k < S; ++k) {
        const size_t i = size_t(order[size_t(k)].second);
        now.cost += part[i].cost, now.n.H += part[i].n.H, now.n.g += part[i].n.g;
        then.cost += base[i].cost, then.n.H += base[i].n.H, then.n.g += base[i].n.g;
      }
      return settled(now) - settled(then);
    };
    C[j + H] = total(0);
    rise = C[j + H] / std::sqrt(sq), spread = total(2) / std::sqrt(sq);
  };
  evaluate(-H, r.rise[0], r.spread[0]);
  evaluate(H, r.rise[1], r.spread[1]);
  if (std::min(r.rise[0], r.rise[1]) < cfg_.profile_rise || std::min(r.spread[0], r.spread[1]) < cfg_.profile_spread) return r;
  double unused[2];
  for (int j = -H + 1; j < H; ++j)
    if (j) evaluate(j, unused[0], unused[1]);
  // Parabola through all shifts: C = c0 + c1 s + c2 s^2.
  M3 A = M3::Zero();
  V3 b = V3::Zero();
  for (int j = -H; j <= H; ++j) {
    const V3 f(1.0, j * h, j * h * j * h);
    A += f * f.transpose(), b += f * C[j + H];
  }
  const V3 c = A.ldlt().solve(b);
  r.curvature = 2.0 * c[2];
  if (!(c[2] > 0)) return r;
  r.shift = -c[1] / (2.0 * c[2]);
  r.sigma = std::sqrt(1.0 / (r.curvature * cfg_.information_scale) + 1e-4);
  r.ok = std::fabs(r.shift) < 0.6 * H * h;
  return r;
}

// Mean velocity of the IMU between `since` and now according to the legs (or to the fact that the robot stands still), IMU frame.
bool Lio::witness(double since, V3& v) const {
  if (!(heard_.sigma > 0)) return false;
  std::lock_guard<std::mutex> lock(imu_mutex_);
  V3 sum = V3::Zero();
  int n = 0;
  for (const auto& s : velocity_)
    if (s.t > since && s.t <= x_.t + 0.005) sum += s.v, ++n;
  v = n > 1 ? V3(sum / n) : heard_.v;
  return true;
}

// Marks the points in the two sectors that say most about the motion along the axis, as far as they do.
void Lio::blame(const V3& axis) {
  constexpr int S = 8;
  mask_.assign(match_.size(), 0);
  std::array<double, S> weight{};
  const M3f R = x_.R.cast<float>();
  const V3f p = x_.p.cast<float>(), a = axis.cast<float>();
  for (size_t i = 0; i < match_.size(); ++i) {
    SurfelMatch s;
    if (!map_.match(R * match_[i] + p, float(cfg_.gate_final), s)) continue;
    const float g = s.normal.dot(a), g1 = s.e1.dot(a), g2 = s.normal.cross(s.e1).dot(a);
    if (double(g * g) < cfg_.degeneracy_sigma * cfg_.degeneracy_sigma * double(s.tilt1 * g1 * g1 + s.tilt2 * g2 * g2) || g * g < 0.05f) continue;
    const V3f d = R * match_[i];
    const int k = std::min(S - 1, int((std::atan2(d.y(), d.x()) + float(M_PI)) * float(S / (2 * M_PI))));
    mask_[i] = uint8_t(k + 1), weight[size_t(k)] += double(g * g);
  }
  std::array<int, S> order;
  for (int k = 0; k < S; ++k) order[size_t(k)] = k;
  std::sort(order.begin(), order.end(), [&](int i, int j) { return weight[size_t(i)] > weight[size_t(j)]; });
  for (uint8_t& m : mask_) m = m == order[0] + 1 || m == order[1] + 1;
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
  const double pause = t1 - x_.t;
  propagate(t0 + cfg_.lidar_time_offset, t1, path, r.clipped_imu, r.imu_gap);
  r.distorted = blind_ > 0.3 * (t_end - t0);
  // A scan of unknown shape can be followed from the one right before it. After a longer pause its fit would be a guess that
  // looks certain, and the search with the next good scan would not reach far enough to correct it.
  adrift_ = levelled_ && r.distorted && (adrift_ || pause > 1.5 * (t_end - t0));
  r.ms_propagate = ms_since(start);

  auto mark = Clock::now();
  undistort(path, t0, xyz, rel_time, n);
  r.points_valid = int(points_.size());
  downsample(points_, cfg_.match_leaf, size_t(cfg_.max_match_points), match_);
  downsample(points_, cfg_.map_leaf, 0, insert_);
  r.points_match = int(match_.size());
  r.ms_undistort = ms_since(mark);

  mark = Clock::now();
  const NavState predicted = x_;
  unsure_ |= hole_ > 0 || pause > cfg_.search_after;
  if (levelled_ && unsure_ && !r.distorted) search(), unsure_ = false;
  significant_.clear();
  update_velocity();
  const NavState prior = x_;
  const M18 P_prior = P_;
  std::array<bool, 6> ignored{}, banned{};
  Weak weak;
  // Size of the part of a pose error along weak direction k [m]. Rotations count with 3 m of leverage, the typical distance
  // of the structure around the robot. A direction may mix both: turning about a point away from the robot.
  V6 metric;
  metric << V3::Constant(9.0), V3::Ones();
  auto along = [&](int k) -> V6 { return metric.cwiseProduct(weak.v.col(k)) / std::sqrt(weak.v.col(k).dot(metric.cwiseProduct(weak.v.col(k)))); };
  M18 Lambda;
  bool registered = false;
  M6 A_last = M6::Zero();
  mask_.clear();
  auto align = [&](const M18& P_start) {
    x_ = prior, weak = Weak(), registered = r.rejected = false;
    ignored.fill(false), banned.fill(false);
    if (map_.size() == 0 || match_.size() < 50 || adrift_) return;
    const M18 Pinv = P_start.llt().solve(M18::Identity());
    const double sr2 = cfg_.range_noise * cfg_.range_noise, sb2 = cfg_.bearing_noise * cfg_.bearing_noise;
    const V3f origin = cfg_.T_imu_lidar.p.cast<float>();
    const int count = int(match_.size());
    bool judged = false;
    for (int it = 0; it < cfg_.max_iterations; ++it) {
      const double u = cfg_.max_iterations > 1 ? double(it) / double(cfg_.max_iterations - 1) : 1.0;
      const float gate = float(cfg_.gate_initial + u * (cfg_.gate_final - cfg_.gate_initial));
      const M3f R = x_.R.cast<float>();
      const V3f p = x_.p.cast<float>();
      Normal sum;
      auto accumulate = [&](bool judge) {
        sum = Normal();
#pragma omp parallel num_threads(cfg_.threads) if (cfg_.threads > 1)
        {
          Normal part;
#pragma omp for schedule(static) nowait
          for (int i = 0; i < count; ++i) {
            const V3f& q = match_[size_t(i)];
            SurfelMatch s;
            if ((!mask_.empty() && mask_[size_t(i)]) || !map_.match(R * q + p, gate, s)) continue;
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
            if (judge || weak.count) {
              // Derivatives of h with respect to the two ways in which the normal can be tilted.
              const V3f e2 = s.normal.cross(s.e1);
              V6 t1, t2;
              t1.head<3>() = q.cross(R.transpose() * s.e1).cast<double>();
              t1.tail<3>() = s.e1.cast<double>();
              t2.head<3>() = q.cross(R.transpose() * e2).cast<double>();
              t2.tail<3>() = e2.cast<double>();
              if (judge) {
                part.N.noalias() += (w * double(s.tilt1) * t1) * t1.transpose();
                part.N.noalias() += (w * double(s.tilt2) * t2) * t2.transpose();
              }
              const V6 full = h;
              for (int k = 0; k < weak.count; ++k) {
                const double g = weak.v.col(k).dot(full), g1 = weak.v.col(k).dot(t1), g2 = weak.v.col(k).dot(t2);
                const double noise = double(s.tilt1) * g1 * g1 + double(s.tilt2) * g2 * g2;
                if (g * g < cfg_.degeneracy_sigma * cfg_.degeneracy_sigma * noise)
                  h.noalias() -= g * weak.u.col(k);
                else {
                  part.kept[k] += w * g * g;
                  if (k == 0) part.rows.push_back({p.x() + (R * q).x(), p.y() + (R * q).y(), p.z() + (R * q).z(), s.normal.x(), s.normal.y(), s.normal.z(),
                                                   float(s.level), float(std::sqrt(g * g / std::max(noise, 1e-300))), float(w * g * g)});
                }
              }
            }
            part.A.noalias() += (w * h) * h.transpose();
            part.b.noalias() += (w * z) * h;
            part.ss += z * z;
            part.ns += std::min(nz * nz, 25.0);
            ++part.m;
          }
#pragma omp critical
          sum += part;
        }
      };
      const double threshold = disputed_ ? std::max(cfg_.degeneracy_ratio, cfg_.dispute_ratio) : cfg_.degeneracy_ratio;
      const bool judge = !judged && threshold > 0;
      judged = true;
      accumulate(judge);
      if (sum.m < 30) break;
      if (judge) {
        // Generalised eigenvectors of (measured, noise) information: V' N V = I, V' A V = diag(ratio).
        // Errors of the map normals make every direction look observed. Where that explains the information,
        // the pull goes towards the old point pattern and holds the pose back while the robot walks.
        sum.N.diagonal().array() += 1e-9 * (1.0 + sum.A.diagonal().array());
        Eigen::GeneralizedSelfAdjointEigenSolver<M6> es(sum.A, sum.N);
        if (es.info() == Eigen::Success) {
          r.information_ratio = es.eigenvalues()[0];
          for (int k = 0; k < 6 && es.eigenvalues()[k] < threshold; ++k) {
            weak.v.col(k) = es.eigenvectors().col(k);
            weak.u.col(k) = sum.N * es.eigenvectors().col(k);
            weak.count = k + 1;
          }
        }
        if (weak.count) accumulate(false);  // again, now without the noise in the weak directions
      }
      M6& A = sum.A;
      V6& b = sum.b;
      r.weak_directions = weak.count;
      significant_.swap(sum.rows);
      r.ignored_directions = 0;
      ignored.fill(false);
      for (int k = 0; k < weak.count; ++k) {
        r.kept_information = k == 0 ? sum.kept[k] : std::min(r.kept_information, sum.kept[k]);
        if (sum.kept[k] >= cfg_.degeneracy_kept && !banned[size_t(k)]) continue;
        ignored[size_t(k)] = true;
        // Too little real structure in this direction: leave it to the IMU and the velocity measurements.
        const M6 K = M6::Identity() - weak.u.col(k) * weak.v.col(k).transpose();
        A = K * A * K.transpose();
        b = K * b;
        ++r.ignored_directions;
      }
      const bool blind = cfg_.blind_axis.squaredNorm() > 0;
      if (blind) {  // as if this scan had an unknown offset along the axis: marginalise it
        V6 v = V6::Zero();
        v.tail<3>() = cfg_.blind_axis.normalized();
        const V6 Av = A * v;
        const double vAv = std::max(1e-12, v.dot(Av));
        b -= Av * (v.dot(b) / vAv);
        A -= Av * Av.transpose() / vAv;
        r.ignored_directions = std::max(1, r.ignored_directions);
      }
      const V18 d = boxminus(x_, prior);
      M18 J = M18::Identity();
      J.block<3, 3>(0, 0) = right_jacobian_inv(d.head<3>());
      const Eigen::Matrix<double, 18, 18> JtP = J.transpose() * Pinv;
      Lambda = JtP * J;
      Lambda.topLeftCorner<6, 6>() += 0.5 * (A + A.transpose());
      V18 rhs = -(JtP * d);
      rhs.head<6>() -= b;
      const V18 dx = Lambda.ldlt().solve(rhs);
      if (!dx.allFinite()) break;
      boxplus(x_, dx);
      {
        // Planes are matched where the prediction puts them, so a scan can only confirm small corrections. A large
        // one along a direction that is hardly observed is noise that met a very uncertain prior.
        const V18 total = boxminus(x_, prior);
        bool again = false;
        for (int k = 0; k < weak.count; ++k) {
          if (ignored[size_t(k)]) continue;
          if (std::fabs(along(k).dot(total.head<6>())) > cfg_.max_weak_correction)
            banned[size_t(k)] = again = true;
        }
        if (again) {
          x_ = prior;
          it = -1;
          continue;
        }
        if (total.segment<3>(3).norm() > cfg_.max_correction || total.head<3>().norm() > cfg_.max_correction / 3.0) {
          x_ = prior;
          r.rejected = true;
          registered = false;
          break;
        }
      }
      registered = true;
      A_last = A;
      r.iterations = it + 1;
      r.matched = sum.m;
      r.residual_rms = std::sqrt(sum.ss / sum.m);
      r.normalized_rms = std::sqrt(sum.ns / sum.m);
      if (it >= 1 && dx.head<3>().norm() < 2e-4 && dx.segment<3>(3).norm() < 5e-4) break;
    }
  };
  V3 legs;
  const double span = x_.t - path.front().t, share = 1.0 - std::exp(-span / cfg_.dispute_time);
  const bool heard = cfg_.dispute_speed > 0 && levelled_ && span > 1e-3 && witness(path.front().t, legs);
  auto compare = [&](V3& average) { average += share * ((x_.p - path.front().p) / span - x_.R * legs - average); };
  bool seen = false;         // the scan itself tells the position along the disputed axis
  if (heard && disputed_) {  // what the whole scan would say, with a prior that does not take sides
    M18 loose = P_;
    loose.block<3, 3>(3, 3) += 0.25 * axis_ * axis_.transpose();
    align(loose);
    if (registered) {
      V18 c = V18::Zero();
      c.segment<3>(3) = axis_;
      seen = std::sqrt(c.dot(Lambda.ldlt().solve(c))) < 0.1;
      if (seen) compare(dispute_);
      blame(axis_);
    }
  }
  align(P_);
  double lost = 0;      // displacement that the scans may have kept from us [m]
  if (heard && registered) {
    compare(disputed_ ? rest_ : dispute_);
    pace_ += share * (legs.norm() - pace_);
    const double size = dispute_.norm(), limit = cfg_.dispute_speed + cfg_.dispute_share * pace_;
    if (!disputed_ && size > limit) {
      disputed_ = true, agreed_ = silent_ = 0, lost = cfg_.dispute_time * size;
      rest_ = 0.9 * dispute_;      // a few scans show whether the rest of the scan says the same or sides with the legs
    }
    if (disputed_ && size > limit) axis_ = dispute_ / size;
    // Trust returns when the scan speaks and agrees with the legs, or when there has been nothing to argue about for long.
    agreed_ = !seen ? agreed_ : size < 0.4 * limit ? agreed_ + span : 0.0;
    silent_ = seen ? 0.0 : silent_ + span;
    if (disputed_ && (agreed_ > 1.0 || silent_ > 10.0)) disputed_ = false, dispute_.setZero(), agreed_ = silent_ = 0;
    r.conflict = disputed_ && rest_.norm() > limit;
    if (r.conflict) lost_ += rest_.norm() * span;
  }
  deaf_ = heard ? 0.0 : deaf_ + span;
  if (deaf_ > 1.0) disputed_ = false, dispute_.setZero(), agreed_ = silent_ = pace_ = 0;      // the witness has left
  if (lost > 0) lost_ = lost;
  if (!disputed_) lost2_ += lost_ * lost_, lost_ = 0;
  r.dispute = dispute_, r.disputed = disputed_;
  if (registered) {
    P_ = Lambda.llt().solve(M18::Identity());
    P_ = 0.5 * (P_ + P_.transpose()).eval();
    // The normals say nothing along these directions, but the scan as a whole may.
    std::vector<std::pair<V6, Profile>> fits;
    std::array<bool, 6> kept{};
    for (int k = 0; k < weak.count; ++k) {
      if (!ignored[size_t(k)]) continue;
      const V6 c = along(k), v = weak.v.col(k) / std::sqrt(weak.v.col(k).dot(metric.cwiseProduct(weak.v.col(k))));
      // Position and heading have no other reference, so what this scan did to them is undone below. Roll and pitch have one:
      // gravity, by way of the velocity. Undoing them as well cuts the gyro bias loose, and the tilt runs away.
      kept[size_t(k)] = 9.0 * (x_.R * v.head<3>()).head<2>().squaredNorm() > cfg_.degeneracy_tilt;
      if (cfg_.profile_step > 0) {
        fits.emplace_back(c, slide(v));
        kept[size_t(k)] |= fits.back().second.ok && c.head<3>().norm() / 3.0 > c.tail<3>().norm();
      }
    }
    const NavState fitted = x_;
    if (r.ignored_directions > 0) {
      Eigen::Matrix<double, 14, 18> C = Eigen::Matrix<double, 14, 18>::Zero();
      int rows = 0;
      if (cfg_.blind_axis.squaredNorm() > 0) {
        C.block<1, 3>(rows++, 3) = cfg_.blind_axis.normalized().transpose();
        C.block<1, 3>(rows++, 6) = cfg_.blind_axis.normalized().transpose();
      }
      for (int k = 0; k < weak.count; ++k) {
        if (!ignored[size_t(k)] || kept[size_t(k)]) continue;
        const V6 c = along(k);
        C.block<1, 6>(rows++, 0) = c.transpose();     // the pose along the direction
        C.block<1, 3>(rows, 6) = c.tail<3>().transpose();
        C.block<1, 3>(rows++, 9) = -c.head<3>().transpose();   // and how fast its error grows: speed and gyro bias
      }
      forget(P_prior, prior, C.topRows(rows));
    }
    for (const auto& [c, f] : fits) {
      const double e = c.dot(boxminus(fitted, x_).head<6>()) + f.shift, var = c.dot(P_.topLeftCorner<6, 6>() * c);
      const bool use = f.ok && e * e < 16.0 * (var + f.sigma * f.sigma);
      ++r.profiles;
      if (!use) continue;
      ++r.profiles_used;
      const V18 K = P_.leftCols<6>() * c / (var + f.sigma * f.sigma);
      const Eigen::Matrix<double, 1, 18> cP = c.transpose() * P_.topRows<6>();
      P_ -= K * cP;
      P_ = 0.5 * (P_ + P_.transpose()).eval();
      boxplus(x_, V18(K * e));
      --r.ignored_directions;
    }
    Eigen::SelfAdjointEigenSolver<M3> es(A_last.block<3, 3>(3, 3));
    for (int k = 0; k < 3; ++k) r.localizability[k] = 1.0 / std::sqrt(std::max(es.eigenvalues()[k], 1e-9));
  }
  if (r.distorted) {          // the scan was bent by a motion nobody has measured, the fit is not worth what it claims
    P_.topLeftCorner<6, 6>().diagonal().array() += 0.05 * 0.05;
    P_.block<3, 3>(6, 6).diagonal().array() += 0.2 * 0.2;
  }
  if (lost > 0) {
    const M3 along = axis_ * axis_.transpose();
    P_.block<3, 3>(3, 3) += lost * lost * along;
    P_.block<3, 3>(6, 6) += dispute_.squaredNorm() * along;
  }
  {
    Eigen::SelfAdjointEigenSolver<M3> es(P_.block<3, 3>(3, 3));
    // The scans that were wrong have shrunk the covariance as well, so the way that may be lost is counted apart from it.
    r.position_sigma = std::sqrt(std::max(0.0, es.eigenvalues()[2]) + lost_ * lost_ + lost2_);
    r.weak_direction = es.eigenvectors().col(2);
  }
  r.ms_match = ms_since(mark);

  mark = Clock::now();
  const SE3 T_end(x_.R, x_.p);
  // History: intra-scan motion comes from the IMU; the registration correction is blended in
  // over the scan so that the published trajectory has no steps at scan boundaries.
  {
    const SE3 T_prior(predicted.R, predicted.p);
    const V3 dth = so3_log(T_prior.R.transpose() * T_end.R), dp = T_end.p - T_prior.p, dv = x_.v - predicted.v;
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
  if (!r.distorted) insert_map(insert_, T_end);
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
  if (cfg_.prune_every > 0 && scan_ % uint32_t(cfg_.prune_every) == 0) map_.prune(x_.p, scan_);
  r.ms_map = ms_since(mark);

  r.ok = registered || scan_ == 1;
  if (r.ok) bridged_ = 0;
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
    const double dt = a.t - s.t, held = std::min(dt, cfg_.max_imu_hold);     // a sample does not speak for the hole before it
    body_rate = a.w - s.bg;
    const V3 aw = s.R * (a.a - s.ba) + s.g;
    s.p += s.v * dt + 0.5 * held * held * aw;
    s.v += aw * held;
    s.R = s.R * so3_exp(body_rate * held);
    s.t = a.t;
  }
  const double rest = t - s.t;
  if (rest > 0) {
    s.p += s.v * rest;
    s.R = s.R * so3_exp(body_rate * std::min(rest, cfg_.max_imu_hold));      // the gait turns back soon, a long hole must not look like a fall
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

std::vector<std::array<double, 14>> Lio::history_after(double t) const {
  std::vector<std::array<double, 14>> out;
  std::lock_guard<std::mutex> lock(history_mutex_);
  const auto first = std::upper_bound(history_.begin(), history_.end(), t, [](double v, const Stamped& a) { return v < a.t; });
  out.reserve(size_t(history_.end() - first));
  for (auto it = first; it != history_.end(); ++it) {
    const Eigen::Quaterniond q(it->T.R);
    const V3 &p = it->T.p, &v = it->v, &w = it->w;
    out.push_back({it->t, q.x(), q.y(), q.z(), q.w(), p.x(), p.y(), p.z(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()});
  }
  return out;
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
  disputed_ = false, dispute_.setZero();
  agreed_ = silent_ = lost_ = lost2_ = 0;
  std::lock_guard<std::mutex> lock(history_mutex_);
  history_.clear();
  published_ = x_;
}

}  // namespace g1rt
