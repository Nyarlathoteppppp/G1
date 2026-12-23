// Minimal ray-cast world used by the simulator and by tests with exact ground truth.
// Primitives: oriented boxes and vertical cylinders with procedural textures. A BVH keeps LiDAR and
// camera simulation fast enough for closed-loop runs on a CPU.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {

struct Primitive {
  int shape = 0;  // 0 box, 1 vertical cylinder (half.x = radius, half.z = half height)
  M3f R = M3f::Identity();  // world_from_local
  V3f c = V3f::Zero();
  V3f half = V3f::Ones();
  V3f color_a = V3f(0.7f, 0.7f, 0.7f), color_b = V3f(0.5f, 0.5f, 0.5f);
  float checker = 0.5f;  // edge of the checker pattern [m], 0 disables it
  float noise = 0.15f;   // amplitude of the fine texture
  int id = 0;
  bool dynamic = false;
  float specular = 0.f;
};

struct Hit {
  float t = std::numeric_limits<float>::infinity();
  int prim = -1;
  V3f normal = V3f::Zero();
};

class Scene {
 public:
  int add(const Primitive& p) {
    prims_.push_back(p);
    dirty_ = true;
    return int(prims_.size()) - 1;
  }
  size_t size() const { return prims_.size(); }
  const Primitive& at(int i) const { return prims_[size_t(i)]; }
  // Dynamic primitives stay outside the tree, so moving them is free.
  void move(int i, const V3f& c, const M3f& R) {
    prims_[size_t(i)].c = c;
    prims_[size_t(i)].R = R;
    if (!prims_[size_t(i)].dynamic) dirty_ = true;
  }
  void set_active(int i, bool on) {
    if (active_.size() < prims_.size()) active_.resize(prims_.size(), 1);
    active_[size_t(i)] = on;
    if (!prims_[size_t(i)].dynamic) dirty_ = true;
  }

  void build() {
    if (!dirty_) return;
    active_.resize(prims_.size(), 1);
    order_.clear();
    dynamic_.clear();
    lo_.resize(prims_.size());
    hi_.resize(prims_.size());
    for (size_t i = 0; i < prims_.size(); ++i) {
      if (prims_[i].dynamic) {
        dynamic_.push_back(int(i));
        continue;
      }
      if (!active_[i]) continue;
      V3f e;
      if (prims_[i].shape == 0) e = prims_[i].R.cwiseAbs() * prims_[i].half;
      else e = V3f(prims_[i].half.x(), prims_[i].half.x(), prims_[i].half.z());
      lo_[i] = prims_[i].c - e;
      hi_[i] = prims_[i].c + e;
      order_.push_back(int(i));
    }
    nodes_.clear();
    if (!order_.empty()) split(0, int(order_.size()));
    dirty_ = false;
  }

  Hit cast(const V3f& o, const V3f& d, float tmax) const {
    Hit h;
    h.t = tmax;
    if (!nodes_.empty()) {
      const V3f inv = d.cwiseInverse();
      int stack[64], sp = 0;
      stack[sp++] = 0;
      while (sp) {
        const Node& n = nodes_[size_t(stack[--sp])];
        const V3f a = (n.lo - o).cwiseProduct(inv), b = (n.hi - o).cwiseProduct(inv);
        const float t0 = std::max(a.cwiseMin(b).maxCoeff(), 0.f), t1 = std::min(a.cwiseMax(b).minCoeff(), h.t);
        if (!(t0 <= t1)) continue;
        if (n.count) {
          for (int i = 0; i < n.count; ++i) test(order_[size_t(n.first + i)], o, d, h);
        } else {
          stack[sp++] = n.left;
          stack[sp++] = n.right;
        }
      }
    }
    for (int i : dynamic_)
      if (active_[size_t(i)]) test(i, o, d, h);
    if (h.prim < 0) h.t = std::numeric_limits<float>::infinity();
    return h;
  }

  // Linear RGB in [0, 1] of the surface point p on primitive i. Independent of the viewer unless specular.
  V3f albedo(int i, const V3f& p, const V3f& n) const {
    const Primitive& m = prims_[size_t(i)];
    const V3f q = m.R.transpose() * (p - m.c);
    const V3f ln = (m.R.transpose() * n).cwiseAbs();
    float u, v;
    if (ln.z() > 0.7f) u = q.x(), v = q.y();
    else if (ln.x() > ln.y()) u = q.y(), v = q.z();
    else u = q.x(), v = q.z();
    V3f c = m.color_a;
    if (m.checker > 0 && ((ifloor(u / m.checker) + ifloor(v / m.checker)) & 1)) c = m.color_b;
    const float g = 1.f + m.noise * (2.f * value_noise(u * 6.f + 31.f * float(m.id), v * 6.f) - 1.f) +
                    0.5f * m.noise * (2.f * value_noise(u * 23.f, v * 23.f + 17.f * float(m.id)) - 1.f);
    return (c * g).cwiseMax(0.02f).cwiseMin(1.f);
  }

  V3f shade(const Hit& h, const V3f& o, const V3f& d) const {
    const V3f p = o + d * h.t;
    const Primitive& m = prims_[size_t(h.prim)];
    const V3f light = V3f(0.35f, 0.25f, 0.9f).normalized();
    const float lambert = 0.55f + 0.45f * std::fabs(h.normal.dot(light));
    V3f c = albedo(h.prim, p, h.normal) * lambert;
    if (m.specular > 0) {
      const V3f r = d - 2.f * d.dot(h.normal) * h.normal;
      c.array() += m.specular * std::pow(std::max(0.f, r.dot(light)), 20.f);
    }
    return c;
  }

 private:
  struct Node {
    V3f lo, hi;
    int left = -1, right = -1, first = 0, count = 0;
  };

  static float hash2(int x, int y) {
    uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return float((h ^ (h >> 16)) & 0xffffu) / 65535.f;
  }
  static float value_noise(float x, float y) {
    const int i = ifloor(x), j = ifloor(y);
    float a = x - float(i), b = y - float(j);
    a = a * a * (3 - 2 * a);
    b = b * b * (3 - 2 * b);
    return (hash2(i, j) * (1 - a) + hash2(i + 1, j) * a) * (1 - b) + (hash2(i, j + 1) * (1 - a) + hash2(i + 1, j + 1) * a) * b;
  }

  int split(int first, int count) {
    Node n;
    n.lo = V3f::Constant(std::numeric_limits<float>::infinity());
    n.hi = -n.lo;
    for (int i = first; i < first + count; ++i) {
      n.lo = n.lo.cwiseMin(lo_[size_t(order_[size_t(i)])]);
      n.hi = n.hi.cwiseMax(hi_[size_t(order_[size_t(i)])]);
    }
    const int id = int(nodes_.size());
    nodes_.push_back(n);
    if (count <= 2) {
      nodes_[size_t(id)].first = first;
      nodes_[size_t(id)].count = count;
      return id;
    }
    int axis;
    (n.hi - n.lo).maxCoeff(&axis);
    const int mid = first + count / 2;
    std::nth_element(order_.begin() + first, order_.begin() + mid, order_.begin() + first + count, [&](int a, int b) {
      return lo_[size_t(a)][axis] + hi_[size_t(a)][axis] < lo_[size_t(b)][axis] + hi_[size_t(b)][axis];
    });
    const int l = split(first, mid - first), r = split(mid, first + count - mid);
    nodes_[size_t(id)].left = l;
    nodes_[size_t(id)].right = r;
    return id;
  }

  void test(int i, const V3f& o, const V3f& d, Hit& h) const {
    const Primitive& m = prims_[size_t(i)];
    if (m.shape == 0) {
      const V3f q = m.R.transpose() * (o - m.c), e = m.R.transpose() * d;
      float t0 = 1e-4f, t1 = h.t;
      int ax = -1;
      float sg = 0;
      for (int k = 0; k < 3; ++k) {
        const float inv = 1.f / e[k];
        float a = (-m.half[k] - q[k]) * inv, b = (m.half[k] - q[k]) * inv;
        float s = -1.f;
        if (a > b) std::swap(a, b), s = 1.f;
        if (a > t0) t0 = a, ax = k, sg = s;
        if (b < t1) t1 = b;
        if (!(t0 <= t1)) return;
      }
      if (ax < 0) return;  // origin inside the box
      h.t = t0;
      h.prim = i;
      h.normal = sg * m.R.col(ax);
    } else {
      const float r = m.half.x(), hz = m.half.z();
      const float ox = o.x() - m.c.x(), oy = o.y() - m.c.y(), oz = o.z() - m.c.z();
      const float a = d.x() * d.x() + d.y() * d.y();
      if (a > 1e-12f) {
        const float b = ox * d.x() + oy * d.y(), c = ox * ox + oy * oy - r * r, disc = b * b - a * c;
        if (disc > 0) {
          const float t = (-b - std::sqrt(disc)) / a;
          const float z = oz + t * d.z();
          if (t > 1e-4f && t < h.t && std::fabs(z) < hz) {
            h.t = t;
            h.prim = i;
            h.normal = V3f((ox + t * d.x()) / r, (oy + t * d.y()) / r, 0);
          }
        }
      }
      if (std::fabs(d.z()) > 1e-9f) {
        const float t = ((d.z() > 0 ? -hz : hz) - oz) / d.z();
        const float x = ox + t * d.x(), y = oy + t * d.y();
        if (t > 1e-4f && t < h.t && x * x + y * y < r * r) {
          h.t = t;
          h.prim = i;
          h.normal = V3f(0, 0, d.z() > 0 ? -1.f : 1.f);
        }
      }
    }
  }

  std::vector<Primitive> prims_;
  std::vector<uint8_t> active_;
  std::vector<V3f> lo_, hi_;
  std::vector<int> order_, dynamic_;
  std::vector<Node> nodes_;
  bool dirty_ = true;
};

}  // namespace g1rt
