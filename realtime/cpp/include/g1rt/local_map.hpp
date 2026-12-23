// Rolling local map around the robot: occupancy with free-space evidence, moving objects,
// ground and traversability. It lives in the odometry frame, so loop closures never move
// obstacles under a planner that is running.
#pragma once
#include <cstdint>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {

enum CellState : uint8_t { kUnknown = 0, kFree = 1, kObstacle = 2, kDrop = 3 };

struct LocalMapConfig {
  double cell = 0.08;                 // voxel edge, also the 2D grid resolution [m]
  int nx = 160, ny = 160, nz = 40;    // window size in voxels
  double z_below = 1.2;               // window bottom below the foot height [m]

  float hit = 0.85f, miss = -0.40f, lo = -2.4f, hi = 3.6f, occupied = 0.7f;
  float confident_free = -1.2f;       // below this a voxel counts as reliably empty
  float hit_in_free = 0.35f;          // slower build-up where the space used to be empty
  double max_clear_range = 9.0;       // rays clear at most this far [m]
  double end_margin = 0.14;           // rays stop clearing this far before the return [m]
  int ray_stride = 1;

  double robot_height = 1.40;         // everything lower than this above the ground is an obstacle [m]
  double step_height = 0.06;          // larger height differences are not walkable [m]
  double drop_height = 0.10;          // ground lower than this next to walkable ground is an edge [m]
  double max_slope = 0.27;            // tan of the steepest walkable slope
  double obstacle_hold = 0.4;         // fresh returns block for this long even without evidence [s]
  int min_recent_hits = 2;

  // Moving objects.
  double cluster_gap = 0.25;          // [m]
  int min_cluster_points = 8;
  double min_object_height = 0.35;    // [m]
  double max_object_size = 1.4;       // [m]
  double association_gate = 0.8;      // [m]
  double track_timeout = 0.8;         // [s]
  int confirm_hits = 3;
};

struct Track {
  int id = 0;
  double t = 0;                  // last measurement
  Eigen::Vector2d p, v;          // world
  Eigen::Matrix4d P = Eigen::Matrix4d::Identity();
  double radius = 0.3, z_min = 0, z_max = 0;
  int hits = 0;
  double first_seen = 0;
};

struct LocalMapStats {
  int points = 0, dynamic_points = 0, voxels_touched = 0, cleared = 0, tracks = 0;
  double ms_rays = 0, ms_update = 0, ms_ground = 0, ms_esdf = 0, ms_tracks = 0, ms_total = 0;
};

class LocalMap {
 public:
  explicit LocalMap(const LocalMapConfig& c = {});

  // Points in the odometry frame, `origin` = LiDAR position, `foot` = ground contact point.
  LocalMapStats update(double t, const float* xyz, size_t n, const V3& origin, const V3& foot);

  // Declares a disc as walkable until it has been observed. The LiDAR cannot see the ground next to
  // the feet, so the area the robot stands on has to be bootstrapped.
  void assume_free(double x, double y, double radius, double z);
  // Adds occupancy from a stored map (map reuse).
  void seed(const float* xyz, size_t n);

  const LocalMapConfig& config() const { return cfg_; }
  int width() const { return cfg_.nx; }
  int height() const { return cfg_.ny; }
  // World coordinates of the lower corner of cell (0, 0) of the 2D layers.
  Eigen::Vector2d grid_origin() const { return {double(bx_) * cfg_.cell, double(by_) * cfg_.cell}; }

  // 2D layers, row-major [y][x].
  const std::vector<uint8_t>& state() const { return state_; }
  const std::vector<float>& ground() const { return ground_; }
  const std::vector<float>& esdf() const { return esdf_; }          // to obstacles and drops [m]
  const std::vector<float>& unknown_distance() const { return unk_; }  // to unknown cells [m]
  const std::vector<Track>& tracks() const { return tracks_; }
  const std::vector<int32_t>& dynamic_index() const { return dyn_index_; }

  // Cells (world voxel indices, 3 per entry) that turned from occupied to free since the last call.
  std::vector<int32_t> take_cleared();
  // Occupied voxel centres (x y z logodds) for display.
  std::vector<float> occupied_voxels() const;
  uint32_t scan() const { return scan_; }

 private:
  size_t index(int x, int y, int z) const {
    auto m = [](int a, int n) { return a >= 0 ? a % n : (n - 1 - ((-a - 1) % n)); };
    return (size_t(m(x, cfg_.nx)) * size_t(cfg_.ny) + size_t(m(y, cfg_.ny))) * size_t(cfg_.nz) + size_t(m(z, cfg_.nz));
  }
  bool inside(int x, int y, int z) const {
    return x >= bx_ && x < bx_ + cfg_.nx && y >= by_ && y < by_ + cfg_.ny && z >= bz_ && z < bz_ + cfg_.nz;
  }
  void recenter(const V3& foot);
  void clear_voxel(size_t i);
  void analyse_ground(double t, const V3& foot);
  void track(double t, const float* xyz);
  void distances();

  LocalMapConfig cfg_;
  float inv_;
  int bx_ = 0, by_ = 0, bz_ = 0;
  bool placed_ = false;
  uint32_t scan_ = 0;

  // Per-voxel state (structure of arrays, torus addressing).
  std::vector<float> odds_;
  std::vector<float> zmean_;           // mean height of the returns, relative to the voxel bottom
  std::vector<uint8_t> count_;         // returns used for zmean_
  std::vector<float> last_hit_;        // seconds after t_ref_
  std::vector<uint8_t> recent_;        // returns in the current hold interval
  std::vector<uint32_t> hit_scan_, miss_scan_;
  std::vector<uint16_t> miss_count_;
  double t_ref_ = -1;

  std::vector<uint8_t> assumed_;       // 2D, torus addressing
  std::vector<float> assumed_z_;

  std::vector<size_t> touched_;
  std::vector<int32_t> cleared_, dyn_index_;
  std::vector<uint8_t> state_;
  std::vector<float> ground_, esdf_, unk_;
  std::vector<int> queue_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
};

}  // namespace g1rt
