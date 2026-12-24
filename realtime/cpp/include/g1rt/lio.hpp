// Causal LiDAR-inertial odometry: iterated error-state Kalman filter on a surfel map.
//
// State (18 error dimensions, right perturbation), expressed for the IMU frame:
//   [ dtheta | dp | dv | dbg | dba | dg ]
// The world frame is gravity aligned once the filter has settled ("levelled").
#pragma once
#include <array>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "g1rt/math.hpp"
#include "g1rt/surfel_map.hpp"

namespace g1rt {

using M18 = Eigen::Matrix<double, 18, 18>;
using V18 = Eigen::Matrix<double, 18, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;
using V6 = Eigen::Matrix<double, 6, 1>;

struct Box {  // axis-aligned box in the IMU frame, used for the robot's own body
  V3 lo, hi;
};

struct LioConfig {
  SE3 T_imu_lidar;
  // Only defines the world frame: at the start the body x axis points along world x and the body
  // origin lies above the world origin. Without it the heading of an upside-down IMU is arbitrary.
  SE3 T_body_imu;
  double lidar_time_offset = 0.0;  // added to LiDAR stamps to express them in IMU time [s]

  // Continuous-time noise densities. Deliberately above datasheet values: they also have to
  // absorb aliasing and mounting vibration of a walking robot.
  double gyro_noise = 0.005;       // rad/s/sqrt(Hz)
  double accel_noise = 0.10;       // m/s^2/sqrt(Hz)
  double gyro_bias_walk = 2e-4;    // rad/s^2/sqrt(Hz)
  double accel_bias_walk = 2e-3;   // m/s^3/sqrt(Hz)
  double accel_limit = 38.8;       // |channel| above this is treated as clipped [m/s^2]
  double accel_clip_noise = 2.0;   // noise density used for clipped channels

  double range_noise = 0.02;       // m
  double bearing_noise = 0.0026;   // rad
  double information_scale = 0.2;  // neighbouring returns are correlated, do not count them fully

  double min_range = 0.5, max_range = 40.0;
  double match_leaf = 0.25;        // down-sampling for registration [m]
  double map_leaf = 0.10;          // down-sampling for map insertion [m]
  // A direction without trustworthy normals is asked once more: the scan is moved along it by up to four steps of profile_step
  // and has to fit worse on both sides by profile_rise standard deviations, and still by profile_spread without the two sectors
  // that contribute most. The best position is then used as a measurement. 0 switches it off.
  double profile_step = 0.075;                 // [m]
  double profile_rise = 3.0, profile_spread = 1.0;
  double profile_known = 30;                   // points in a coarse voxel from which on it counts as mapped
  // The scans may lock on to something that moves along with the robot, a person ahead in a bare corridor, and then report
  // with great confidence that the robot does not move. Leg odometry is the witness: when both disagree on average by more
  // than dispute_speed + dispute_share * walking speed, the two sectors that speak most for the motion seen by the scan are
  // left out. On real walks of a G1 (18 min, fast turns included) the average stays 0.03 m/s below. 0 switches it off.
  double dispute_speed = 0.12;                 // [m/s]
  double dispute_share = 0.35;
  double dispute_time = 2.0;                   // time constant of the averages [s]
  double dispute_ratio = 4.0;                  // degeneracy_ratio while they disagree: weak support is what misleads
  int max_match_points = 3000;
  int max_iterations = 5;
  double gate_initial = 0.5, gate_final = 0.15;  // point-to-plane gate, shrinks over iterations [m]
  double huber = 1.5;              // robust threshold in standard deviations
  int threads = 1;               // one scan takes a few ms; more threads only add wake-up jitter

  // Errors of the map normals look like information in directions where nothing is there to be seen (corridor
  // with blank walls, open floor). A pose direction with less than `degeneracy_ratio` times that noise is
  // examined point by point: only normals that lean into it by `degeneracy_sigma` standard deviations count.
  // If they hold less than `degeneracy_kept` of the noise information, LiDAR does not update the direction.
  // The ratio is below 0.4 in a corridor or hall without any structure (synthetic) and above it in 99 % of the scans of all
  // recordings. What is above is real information, and leaving it out costs accuracy.
  double degeneracy_ratio = 0.5, degeneracy_sigma = 6.0, degeneracy_kept = 1.0;
  double degeneracy_tilt = 0.25;  // share of roll and pitch from which on an ignored direction still keeps what gravity tells

  double max_weak_correction = 0.3;  // largest correction one scan may make along a weak direction [m]; rotation: a third, in rad
  double max_correction = 1.0;       // ... and along any direction; a scan that wants more is not used
  V3 blind_axis = V3::Zero();        // tests only: LiDAR does not measure position along this world axis
  double standstill_sigma = 0.03;    // velocity uncertainty assumed while the IMU is perfectly quiet [m/s]; 0: off

  double init_time = 0.5;          // IMU averaging window for the initial attitude [s]
  V3 gyro_bias = V3::Zero(), accel_bias = V3::Zero();  // from an earlier session; standing still cannot separate
  double accel_bias_sigma = 0.063;                     // an accelerometer bias from a tilt of the start pose [m/s^2]
  double level_gravity_sigma = 0.05;  // tangential gravity std [m/s^2] that ends the levelling phase
  double level_min_time = 1.0, level_max_time = 5.0;
  int level_scans = 16;               // scans kept for rebuilding the map after levelling; bounds the pause
  double max_imu_hold = 0.05;         // longer holes in the IMU stream are crossed with the average motion of the last second [s]
  double search_after = 0.5;          // without a scan for this long, or after such a hole, the start pose is searched for [s]
  double history_seconds = 30.0;
  int prune_every = 50;
  bool undistort = true;           // ablation switch
  std::vector<Box> self_filter;
  SurfelMapConfig map;
};

struct ImuSample {
  double t = 0;
  V3 w = V3::Zero(), a = V3::Zero();
};

struct NavState {
  double t = 0;
  M3 R = M3::Identity();
  V3 p = V3::Zero(), v = V3::Zero(), bg = V3::Zero(), ba = V3::Zero();
  V3 g = V3(0, 0, -9.80665);
};

struct LioResult {
  bool ok = false;           // registration was performed
  bool levelled = false;     // world frame is final
  bool just_levelled = false;
  double t = 0;
  SE3 T_world_imu;
  V3 velocity = V3::Zero(), gyro_bias = V3::Zero(), accel_bias = V3::Zero(), gravity = V3::Zero();
  M6 pose_cov = M6::Identity();
  int points_in = 0, points_valid = 0, points_match = 0, matched = 0, iterations = 0, clipped_imu = 0;
  double imu_gap = 0;             // longest interval without an IMU sample during the scan [s]
  double residual_rms = 0;        // metres
  double normalized_rms = 0;      // residual / predicted sigma, about 1 when the noise model is right
  V3 localizability = V3::Zero(); // std [m] that LiDAR alone leaves along each principal direction (ascending info)
  double information_ratio = 0;   // measured over noise information in the weakest direction of the pose
  bool rejected = false;          // the scan asked for an implausible correction and was not used
  bool distorted = false;         // the IMU did not cover the scan: its shape is unknown, so it is in no map
  int weak_directions = 0;        // directions in which only significant normals were used
  int ignored_directions = 0;     // directions without any LiDAR update
  double kept_information = 0;    // significant information in the weakest of them, in units of the noise
  V3 weak_direction = V3::Zero(); // world direction of the largest position uncertainty of the filter
  double position_sigma = 0;      // standard deviation along it [m], after all updates, with what disputes may have cost
  int profiles = 0, profiles_used = 0;           // weak directions tested by moving the scan, and those that it could tell after all
  V3 dispute = V3::Zero();        // average velocity by the scans minus velocity by the legs, world frame [m/s]
  bool disputed = false;          // some objects are left out because they contradict the legs
  bool conflict = false;          // the rest of the scan contradicts them as well: nobody knows how the robot moves
  double ms_propagate = 0, ms_undistort = 0, ms_match = 0, ms_map = 0, ms_total = 0;
  size_t map_cells = 0, map_bytes = 0;
};

class Lio {
 public:
  explicit Lio(const LioConfig& cfg);

  void add_imu(double t, const V3& gyro, const V3& accel);

  // Velocity of the IMU, expressed in the IMU frame, from leg odometry, wheel odometry or knowledge that the
  // robot stands still. Used once per scan with the sample nearest to its end. It bounds the drift where LiDAR
  // sees no structure and is too weak to matter elsewhere; `sigma` has to cover slip and scale errors.
  void add_velocity(double t, const V3& v_imu, double sigma);

  // Points are in the LiDAR frame; rel_time is seconds after t0. Blocks for one registration.
  LioResult process(double t0, double t_end, const float* xyz, const float* rel_time, size_t n);

  // Pose of the IMU in the world at time t: interpolated inside the estimated history,
  // integrated with buffered IMU samples (then constant velocity) after it.
  // Returns false when t is older than the history or nothing has been estimated yet.
  bool pose_at(double t, SE3& T) const;
  // Same, plus world velocity and body rate. `age` is how far t lies beyond the last registration.
  bool state_at(double t, NavState& s, V3& body_rate, double& age) const;
  // Estimated states after time t, one per IMU sample: t, quaternion xyzw, position, world velocity, body rate.
  // Another process can interpolate camera poses with them.
  std::vector<std::array<double, 14>> history_after(double t) const;

  // Undistorted points of the last scan, IMU frame at scan end. Same order as the valid mask.
  const std::vector<V3f>& last_points_imu() const { return points_; }
  const std::vector<int32_t>& last_point_index() const { return index_; }
  // What the weak directions of the last scan were judged by: rows (x y z in the world, nx ny nz, map level,
  // significance in standard deviations, share of the noise information). Empty when nothing was weak.
  const std::vector<std::array<float, 9>>& last_significant() const { return significant_; }

  bool initialized() const { return initialized_; }
  double last_time() const { return x_.t; }
  const NavState& state() const { return x_; }
  const M18& covariance() const { return P_; }
  const SurfelMap& map() const { return map_; }
  SurfelMap& map() { return map_; }
  const LioConfig& config() const { return cfg_; }

  // Places the filter at a known pose (relocalisation or map reuse). Keeps the map.
  void reset_pose(const SE3& T_world_imu, double sigma_rot, double sigma_pos);

 private:
  struct Node {  // start of an interval with constant body rate and world acceleration
    double t;
    M3 R;
    V3 p, v, w, a;
  };
  struct Stamped {
    double t;
    SE3 T;
    V3 v, w;
  };

  bool initialize(double t);
  void propagate(double t_scan, double t_end, std::vector<Node>& path, int& clipped, double& gap);
  void bridge(double t_end, double t_scan, std::vector<Node>& path);
  void search();
  void undistort(const std::vector<Node>& path, double t0, const float* xyz, const float* rel_time, size_t n);
  static void downsample(const std::vector<V3f>& in, double leaf, size_t limit, std::vector<V3f>& out);
  void insert_map(const std::vector<V3f>& pts_imu, const SE3& T);
  bool level(LioResult& r);
  void update_velocity();
  bool witness(double since, V3& v) const;
  void blame(const V3& axis);
  struct Profile {
    double shift = 0, sigma = 0;                    // position of the minimum and its standard deviation [m]
    double rise[2] = {0, 0}, spread[2] = {0, 0};    // cost at both ends over the noise: all points, without the two best sectors
    double curvature = 0;
    bool ok = false;
  };
  Profile slide(const V6& v) const;
  void forget(const M18& P_before, const NavState& before, const Eigen::MatrixXd& C);
  static SE3 node_pose(const Node& a, double t);

  LioConfig cfg_;
  SurfelMap map_;
  NavState x_;
  M18 P_ = M18::Identity();
  bool initialized_ = false, levelled_ = false;
  double t_start_ = 0;
  uint32_t scan_ = 0;
  double hole_ = 0, blind_ = 0;                 // time without IMU data since the last scan, and the part of it during this scan [s]
  double bridged_ = 0;                          // time without IMU data since the last registered scan [s]
  bool unsure_ = false;                         // no scan of known shape has been registered since the last hole
  bool adrift_ = false;                         // ... and the scans of unknown shape since then do not continue an earlier one

  mutable std::mutex imu_mutex_, history_mutex_;
  std::deque<ImuSample> imu_;
  struct VelocitySample {
    double t, sigma;
    V3 v;
  };
  std::deque<VelocitySample> velocity_;
  VelocitySample heard_{0, 0, V3::Zero()};      // velocity measurement used with the last scan
  V3 dispute_ = V3::Zero(), rest_ = V3::Zero(), axis_ = V3::Zero();
  bool disputed_ = false;
  double agreed_ = 0, silent_ = 0, deaf_ = 0;   // time in agreement, without evidence and without a witness [s]
  double lost_ = 0, lost2_ = 0;                 // way that this dispute may have kept from us [m] and the squares of earlier ones
  double pace_ = 0;                             // average speed by the legs [m/s]
  ImuSample last_imu_;
  std::deque<Stamped> history_;
  NavState published_;

  std::vector<V3f> points_, match_, insert_;
  std::vector<uint8_t> mask_;                   // points of match_ to leave out; empty: none
  std::vector<std::array<float, 9>> significant_;
  std::vector<int32_t> index_;
  std::vector<std::pair<SE3, std::vector<V3f>>> level_buffer_;
  int level_skip_ = 0, level_stride_ = 1;
};

}  // namespace g1rt
