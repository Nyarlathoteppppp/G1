// From a depth picture to a few points that can be trusted as obstacles.
#pragma once
#include <cstdint>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {

struct DepthConfig {
  double scale = 0.001;                      // of the pixel values [m]
  int block = 8;                             // edge of the square that gives at most one point [pixel]
  double min_range = 0.28, max_range = 2.0;  // along the optical axis [m]
  double share = 0.25;                       // a thing that fills this part of a block wins over what is behind it
  double tolerance = 0.005, relative_tolerance = 0.02;  // depths that belong to the same surface [m], [share of the depth]
};

// Points in the frame of the lens (x right, y down, z forward), taken from single pixels: a mean over a block would lie
// beside a slanted surface and in the air at the edge of a thing. Pixels with the value 0 have no depth.
std::vector<V3f> depth_points(const uint16_t* image, int width, int height, double fx, double fy, double cx, double cy, const DepthConfig& c);

}  // namespace g1rt
