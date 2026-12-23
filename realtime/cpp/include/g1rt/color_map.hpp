// Persistent coloured voxel map, updated incrementally from LiDAR scans and camera frames.
//
// Geometry comes only from the LiDAR. A camera frame never creates geometry; it adds colour evidence
// to voxels that are visible from the camera pose at the exposure time. Every colour sample carries a
// predicted variance: a projection error of sigma_px pixels turns into a colour error of
// |grad I| * sigma_px, and sigma_px itself follows from the image velocity of the voxel
// (time offset, rolling shutter, motion blur), extrinsic uncertainty and range. Fast phases of the
// gait therefore contribute little, slow phases dominate, without any hard-coded gait model.
//
// Each voxel remembers the keyframe that created it, so a loop closure re-anchors the map with one
// pass over the voxels instead of re-integrating raw data.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "g1rt/camera.hpp"
#include "g1rt/flat_hash.hpp"
#include "g1rt/math.hpp"

namespace g1rt {

struct ColorMapConfig {
  double voxel = 0.05;              // [m]
  double max_color_range = 10.0;    // [m]
  double min_depth = 0.25;          // [m]
  double occlusion_margin = 0.10;   // [m], plus occlusion_slope * depth
  double occlusion_slope = 0.015;
  int zbuffer_shrink = 8;           // depth buffer is this much smaller than the image
  double min_hits = 2;              // voxels with fewer LiDAR hits are not coloured

  // Projection error model.
  double time_sigma = 0.004;        // residual camera/LiDAR time error [s]
  double exposure = 0.008;          // used when the frame does not state its exposure [s]
  double rotation_sigma = 0.002;    // extrinsic + pose [rad]
  double translation_sigma = 0.01;  // extrinsic + pose [m]
  double photometric_sigma = 0.02;  // sensor noise and non-Lambertian residual, linear intensity
  bool motion_weighting = true;     // ablation: off = every sample has the same weight
  bool exposure_compensation = true;
  double gain_leak = 0.01;          // pulls the global brightness gauge back to 1
  double max_information = 4.0e4;   // caps accumulated weight, so the map follows lighting changes
  double outlier_sigma = 3.5;
};

struct ColorVoxel {
  float p[3] = {0, 0, 0};    // mean hit position relative to the block origin [m]
  float rgb[3] = {0, 0, 0};  // linear intensity
  float info = 0;            // accumulated inverse variance
  float var = 0;             // weighted scatter of luminance
  uint32_t last_hit = 0;     // scan index
  uint16_t hits = 0;
  uint16_t views = 0;
  uint16_t local = 0;        // index inside the block, 0..511
  uint16_t owner = 0;        // keyframe that created the voxel
};

struct Frame {
  const uint8_t* bgr = nullptr;
  int stride = 0;            // bytes per row
  Camera camera;
  SE3 T_map_cam;             // pose at the centre of exposure of the middle row
  V3 omega = V3::Zero();     // camera angular rate, camera frame [rad/s]
  V3 velocity = V3::Zero();  // camera velocity, camera frame [m/s]
  double exposure = 0;       // [s], 0 = use the configured value
  double readout = 0;        // rolling-shutter readout of the whole frame [s]
};

struct FrameStats {
  int candidates = 0, projected = 0, visible = 0, updated = 0, first_views = 0;
  float gain[3] = {1, 1, 1};
  int gain_samples = 0;
  float sigma_px_median = 0;
  float residual_median = 0;     // |observed - map| luminance over voxels with previous views
  double ms_cull = 0, ms_depth = 0, ms_color = 0, ms_total = 0;
};

struct FrameSample {  // one visible voxel, for evaluation
  float u, v, depth;
  float predicted[3];  // map colour with the frame gain applied, linear
  float observed[3];   // linear
  float sigma_px;
  uint16_t views;
};

class ColorMap {
 public:
  static constexpr int kEdge = 8, kCells = kEdge * kEdge * kEdge;

  explicit ColorMap(const ColorMapConfig& c = {}) : cfg_(c) {}

  const ColorMapConfig& config() const { return cfg_; }
  ColorMapConfig& config() { return cfg_; }

  void insert(const float* xyz, size_t n, uint16_t owner, uint32_t scan);
  // Removes voxels inside the given cells (edge `cell` metres, integer indices). Used when rays have
  // shown that a region is free again. Voxels hit at or after `keep_from` survive.
  size_t erase_cells(const int32_t* ijk, size_t n, double cell, uint32_t keep_from);

  FrameStats integrate(const Frame& f) { return process(f, true, nullptr); }
  FrameStats evaluate(const Frame& f, std::vector<FrameSample>& out) { return process(f, false, &out); }

  // Moves every voxel by the correction of its owner keyframe and merges voxels that now coincide.
  void reanchor(const std::vector<SE3>& correction);

  struct Extract {
    std::vector<float> xyz, rgb, info, deviation;
    std::vector<int32_t> hits, views, owner;
    std::vector<uint32_t> last_hit;
  };
  // Voxels of blocks modified after `since` (0 = everything).
  void extract(Extract& out, uint64_t since, int min_hits) const;
  // Keys of blocks modified after `since`, so that a viewer can replace them as units.
  std::vector<uint64_t> changed_blocks(uint64_t since) const;
  void extract_block(uint64_t key, Extract& out, int min_hits) const;
  // Restores voxels from an extract (map reuse).
  void load(const float* xyz, const float* rgb, const float* info, const int32_t* hits, const int32_t* views,
            const int32_t* owner, size_t n);
  // Drops blocks farther than `radius` from `center` and returns them for storage on disk.
  void evict(const V3& center, double radius, Extract& out);

  uint64_t version() const { return version_; }
  size_t size() const { return voxels_; }
  size_t blocks() const { return index_.size(); }
  size_t bytes() const;
  size_t colored(int min_views) const;
  double block_size() const { return cfg_.voxel * kEdge; }

 private:
  struct Block {
    uint64_t key = 0;
    uint64_t version = 0;
    bool alive = false;
    std::vector<ColorVoxel> v;
    std::array<uint16_t, kCells> index;  // 0 = empty, otherwise position + 1
  };
  struct Visible {
    int block, slot;
    float u, v, z, sigma_px, scale;
    float obs[3], grad;
  };

  int find_or_create(uint64_t key);
  void release(int id);
  V3f origin(uint64_t key) const;
  static void append(const Block& b, const V3f& o, const ColorVoxel& x, Extract& out);
  FrameStats process(const Frame& f, bool update, std::vector<FrameSample>* out);
  void merge_voxel(const V3f& p, const ColorVoxel& x);

  ColorMapConfig cfg_;
  FlatHash index_;
  std::vector<Block> blocks_;
  std::vector<int> free_;
  size_t voxels_ = 0;
  uint64_t version_ = 1;
  float gain_[3] = {1, 1, 1};
  std::vector<float> zbuf_;
  std::vector<Visible> vis_;
  std::vector<std::vector<uint8_t>> pyr_;
};

}  // namespace g1rt
