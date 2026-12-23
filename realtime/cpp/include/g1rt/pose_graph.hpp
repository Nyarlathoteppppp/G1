// Submap registration and pose-graph optimisation. Runs in the background; the odometry never waits
// for it. The same registration serves loop closure, relocalisation and reuse of stored maps.
#pragma once
#include <vector>

#include "g1rt/math.hpp"
#include "g1rt/surfel_map.hpp"

namespace g1rt {

struct AlignConfig {
  int max_iterations = 25;
  double gate_initial = 1.0, gate_final = 0.12;  // point-to-plane gate [m]
  double huber = 0.03;                           // [m]
  double inlier = 0.08;                          // |distance| counted as agreement [m]
  double leaf = 0.20;                            // down-sampling of the source [m]
};

struct AlignResult {
  bool converged = false;
  SE3 T;                          // target <- source
  double inlier_ratio = 0;        // share of source points within `inlier` of a target plane
  double matched_ratio = 0;       // share with any plane inside the final gate
  double rmse = 0;                // over matched points [m]
  V3 localizability = V3::Zero(); // smallest first: eigenvalues of the translation information per point
  int iterations = 0;
};

class Submap {
 public:
  explicit Submap(const SurfelMapConfig& c = {}) : map_(c) {}
  void add(const float* xyz, size_t n, const SE3& T);
  AlignResult align(const float* xyz, size_t n, const SE3& T0, const AlignConfig& c) const;
  size_t size() const { return map_.size(); }
  const SurfelMap& map() const { return map_; }

 private:
  SurfelMap map_;
  uint32_t stamp_ = 0;
};

struct PoseEdge {
  int i = 0, j = 0;
  SE3 T_ij;                       // pose of j in i
  double sigma_rot = 0.002, sigma_pos = 0.01;
  bool robust = false;            // loop closures can be wrong, odometry cannot
};

struct GraphResult {
  int iterations = 0;
  double cost_before = 0, cost_after = 0;
  std::vector<double> edge_weight;  // final weight of every edge, 1 = fully trusted
  bool ok = false;
};

// Node 0 is fixed. `gravity_sigma` ties roll and pitch of every node to the odometry, whose vertical is
// observed by the accelerometer and must not be bent by a loop closure.
GraphResult optimize_pose_graph(std::vector<SE3>& poses, const std::vector<PoseEdge>& edges, double gravity_sigma, int max_iterations);

void voxel_filter(const std::vector<V3f>& in, double leaf, std::vector<V3f>& out);

}  // namespace g1rt
