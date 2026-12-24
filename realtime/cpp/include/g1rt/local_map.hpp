// Rolling local map around the robot: occupancy with free-space evidence, moving objects,
// ground and traversability. It lives in the odometry frame, so loop closures never move
// obstacles under a planner that is running.
#pragma once
#include <array>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {

enum CellState : uint8_t { kUnknown = 0, kFree = 1, kObstacle = 2, kDrop = 3 };

struct LocalMapConfig {
  // Doors leave a walking humanoid about 10 cm on each side, so the cell must not cost much of that.
  double cell = 0.05;                 // voxel edge, also the 2D grid resolution [m]
  int nx = 256, ny = 256, nz = 64;    // window size in voxels; nx, ny powers of two, nz fixed (bit masks)
  double z_below = 1.2;               // window bottom below the foot height [m]

  float hit = 0.85f, miss = -0.40f, lo = -2.4f, hi = 3.6f, occupied = 0.7f;
  float confident_free = -1.2f;       // below this a voxel counts as reliably empty
  float hit_in_free = 0.35f;          // slower build-up where the space used to be empty
  double max_clear_range = 9.0;       // rays clear at most this far [m]
  double end_margin = 0.14;           // rays stop clearing this far before the return [m]
  double dense_clear_range = 3.5;     // up to here every ray clears, beyond it only every far_stride-th [m]
  int far_stride = 2;
  int covered_run = 3;                // stop a ray after this many voxels in a row that 3 other rays have crossed

  double robot_height = 1.40;         // everything lower than this above the ground is an obstacle [m]
  double step_height = 0.06;          // larger height differences are not walkable [m]
  double drop_height = 0.10;          // ground lower than this next to walkable ground is an edge [m]
  double max_slope = 0.27;            // tan of the steepest walkable slope
  // Fresh returns block at once, whatever the free-space evidence says. A single stray cluster is forgotten after
  // `obstacle_hold`; a voxel with `confirmed_hits` recent returns keeps blocking for `confirmed_hold` after the last
  // one. Most rays pass a rope, a cable or a chair leg, so rays that got through do not prove that it is gone.
  double obstacle_hold = 0.4;         // [s]
  int min_recent_hits = 2;
  double confirmed_hold = 2.0;        // [s]
  int confirmed_hits = 2;
  double evidence_time = 1.0;         // returns fade with this time constant when they are compared [s]
  // Just above the step height the noise of thousands of ground returns imitates small obstacles. Up to this height
  // above the step a voxel only counts with a fair share of the returns that the same column gets.
  double noise_band = 0.06;           // [m]
  double min_share = 0.12;

  // Second sensor: a depth camera that sees the floor before the feet, which is below the view of the LiDAR. The LiDAR has
  // the say wherever it looks: the camera only adds voxels that no ray of the LiDAR has crossed lately, and may only take
  // back what it has added itself. One picture is not enough for an obstacle.
  float near_step = 0.36f, near_hi = 1.5f;   // evidence of one picture, and its limit
  double near_margin = 0.05;          // rays of the camera stop clearing this far before the point [m]

  // Moving objects.
  int static_reach = 1;               // returns this many voxels beside something static are not taken for moving
  double cluster_gap = 0.25;          // [m]
  int min_cluster_points = 8;
  double min_moving_share = 0.1;      // of the returns from there: less than this is the edge of something that stands
  double min_object_height = 0.35;    // [m]
  double max_object_size = 1.4;       // [m]
  double association_gate = 0.8;      // [m]
  double usual_radius = 0.22;         // of a person, for the side that something covers [m]
  double track_accel = 0.3;           // white acceleration of somebody who keeps on walking [m/s^1.5]
  double track_noise = 0.07;          // of the measured centre: swinging arms and legs [m]
  double track_surprise = 3.5;        // squared normalised innovation from which on the old velocity is doubted
  double track_timeout = 0.8;         // [s]
  int confirm_hits = 3;
  double moving_speed = 0.3;          // slower tracks are treated as static obstacles [m/s]
  double turning_time = 0.8;          // ... if they have been slower for this long [s]

  // Places from which somebody may step out unseen.
  double blind_range = 3.0;           // looked for up to this distance [m]
  double blind_low = 0.9, blind_high = 1.6;   // what hides a person reaches into this height above the ground [m]
  double blind_room = 0.25;           // from things that a hidden person needs [m]
};

struct Track {
  int id = 0;
  double t = 0;                  // last measurement
  Eigen::Vector2d p, v;          // world
  Eigen::Matrix4d P = Eigen::Matrix4d::Identity();
  double radius = 0.3, z_min = 0, z_max = 0;
  int hits = 0;
  double first_seen = 0;
  bool walks = false;            // known to be somebody who moves, also in the moment in which he turns round
  double fast = -1e9;            // when it was last faster than `moving_speed`
  Eigen::Vector2d stood;         // where it was seen first, or stopped last
};

struct LocalMapStats {
  int points = 0, dynamic_points = 0, voxels_touched = 0, cleared = 0, tracks = 0;
  double ms_rays = 0, ms_update = 0, ms_near = 0, ms_ground = 0, ms_esdf = 0, ms_tracks = 0, ms_total = 0;
};

// How the floor seen by the depth camera lies above that of the LiDAR: height + slope . (x - origin), least squares.
struct NearOffset {
  int pairs = 0;
  double height = 0, slope_x = 0, slope_y = 0, rms = 0;
};

class LocalMap {
 public:
  explicit LocalMap(const LocalMapConfig& c = {});

  // Points in the odometry frame, `origin` = LiDAR position, `foot` = ground contact point. `near` are the points of a
  // depth camera at `lens`, if there are any.
  LocalMapStats update(double t, const float* xyz, size_t n, const V3& origin, const V3& foot, const float* near = nullptr,
                       size_t n_near = 0, const V3& lens = V3::Zero());

  // Compares points of the depth camera with the ground that the LiDAR has seen. For checking and correcting its mounting.
  NearOffset near_offset(const float* xyz, size_t n, const V3& origin) const;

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
  std::vector<float> unknown_distance() const;                      // to unknown cells [m], computed on demand
  const std::vector<Track>& tracks() const { return tracks_; }
  const std::vector<int32_t>& dynamic_index() const { return dyn_index_; }
  // Points of the depth camera in the last update that count: in a voxel that is occupied now, by whatever sensor.
  const std::vector<int32_t>& near_index() const { return near_index_; }
  // Centres (x y) of walkable or unknown cells that the last scan could not see, next to ones that it saw.
  const std::vector<float>& blind_edges() const { return blind_; }

  // Cells (world voxel indices, 3 per entry) that turned from occupied to free since the last call.
  std::vector<int32_t> take_cleared();
  // Occupied voxel centres (x y z logodds) for display.
  std::vector<float> occupied_voxels() const;
  uint32_t scan() const { return scan_; }

 private:
  static constexpr int kLevels = 64;
  // Torus addressing: columns are contiguous in z, one bit per level in the masks below.
  size_t column(int x, int y) const { return (size_t(x & (cfg_.nx - 1)) << sy_) | size_t(y & (cfg_.ny - 1)); }
  static size_t level(int z) { return size_t(z & (kLevels - 1)); }
  static uint64_t level_bit(int z) { return 1ull << (z & (kLevels - 1)); }
  uint64_t window(uint64_t bits) const {  // of a column, so that bit i stands for level bz_ + i
    const int r = bz_ & (kLevels - 1);
    return r ? (bits >> r) | (bits << (kLevels - r)) : bits;
  }
  bool inside(int x, int y, int z) const {
    return x >= bx_ && x < bx_ + cfg_.nx && y >= by_ && y < by_ + cfg_.ny && z >= bz_ && z < bz_ + cfg_.nz;
  }
  void recenter(const V3& foot);
  void clear_levels(size_t q, uint64_t bits);
  // Calls visit(column, level bit) for the voxels between p and the sensor o, beginning `margin` before p and at most
  // `limit` from the sensor, until it returns false. o has to be inside the window.
  template <class F>
  void walk(const V3f& o, const V3f& p, float margin, float limit, F&& visit) const;
  void add_near(double t, const float* xyz, size_t n, const V3& lens);
  void analyse_ground(double t, const V3& foot);
  void track(double t, const float* xyz, size_t n, const V3& origin, const V3& foot);
  void vacate(const Eigen::Vector2d& a, const Eigen::Vector2d& b, double radius, double floor);
  void distances();
  void find_blind_edges(double t, const float* xyz, size_t n, const V3& origin, const V3& foot);
  std::vector<V3> walking(double t) const;  // position and reach of everybody who is known to move about

  LocalMapConfig cfg_;
  float inv_;
  int sy_ = 0;
  int bx_ = 0, by_ = 0, bz_ = 0;
  bool placed_ = false;
  uint32_t scan_ = 0;

  // Per voxel, [column * 64 + level].
  std::vector<float> odds_;
  std::vector<float> zmean_;           // mean height of the returns, relative to the voxel bottom
  std::vector<float> last_hit_;        // seconds after t_ref_
  std::vector<uint8_t> count_;         // returns used for zmean_
  std::vector<uint16_t> recent_;       // returns that fade with evidence_time, in 1/16, value at last_hit_
  // Per column, one bit per level. A few hundred kilobytes that stay in the cache during the ray walk.
  std::vector<uint64_t> occupied_, fresh_, known_, empty_;   // odds >= occupied, just hit, ever hit, saturated free
  std::vector<uint64_t> hit_, ray1_, ray2_;                  // this scan: returns, crossings (two-bit counter)
  std::vector<uint64_t> near_, near_hit_, near_ray_;         // entered by the depth camera; its points and crossings now
  std::array<std::vector<uint64_t>, 3> through_;             // crossed by the LiDAR in the last three scans
  std::deque<std::pair<float, std::vector<uint32_t>>> fresh_log_;
  size_t settled_ = 0;                 // entries of fresh_log_ whose unconfirmed voxels have been dropped
  double t_ref_ = -1;

  std::vector<uint8_t> assumed_;       // 2D, torus addressing: 1 assumed walkable, more: scans whose rays went through that ground
  std::vector<float> assumed_z_;

  std::vector<int32_t> cleared_, dyn_index_, near_index_;
  std::vector<float> blind_;
  std::vector<uint8_t> state_;
  std::vector<float> ground_, esdf_;
  std::vector<int> queue_;
  std::vector<Track> tracks_;
  int next_id_ = 1;
};

}  // namespace g1rt
