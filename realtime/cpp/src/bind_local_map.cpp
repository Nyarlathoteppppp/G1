#include <optional>

#include "g1rt/bind.hpp"
#include "g1rt/depth.hpp"
#include "g1rt/edt.hpp"
#include "g1rt/local_map.hpp"

namespace g1rt {
namespace {
template <class T>
py::array_t<T> layer(const std::vector<T>& v, int h, int w) {
  py::array_t<T> a({py::ssize_t(h), py::ssize_t(w)});
  std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(T));
  return a;
}
}  // namespace

void bind_local_map(py::module_& m) {
  py::enum_<CellState>(m, "CellState")
      .value("UNKNOWN", kUnknown)
      .value("FREE", kFree)
      .value("OBSTACLE", kObstacle)
      .value("DROP", kDrop);

  py::class_<LocalMapConfig>(m, "LocalMapConfig")
      .def(py::init<>())
      .def_readwrite("cell", &LocalMapConfig::cell)
      .def_readwrite("nx", &LocalMapConfig::nx)
      .def_readwrite("ny", &LocalMapConfig::ny)
      .def_readwrite("nz", &LocalMapConfig::nz)
      .def_readwrite("z_below", &LocalMapConfig::z_below)
      .def_readwrite("hit", &LocalMapConfig::hit)
      .def_readwrite("miss", &LocalMapConfig::miss)
      .def_readwrite("lo", &LocalMapConfig::lo)
      .def_readwrite("hi", &LocalMapConfig::hi)
      .def_readwrite("occupied", &LocalMapConfig::occupied)
      .def_readwrite("confident_free", &LocalMapConfig::confident_free)
      .def_readwrite("hit_in_free", &LocalMapConfig::hit_in_free)
      .def_readwrite("max_clear_range", &LocalMapConfig::max_clear_range)
      .def_readwrite("end_margin", &LocalMapConfig::end_margin)
      .def_readwrite("dense_clear_range", &LocalMapConfig::dense_clear_range)
      .def_readwrite("far_stride", &LocalMapConfig::far_stride)
      .def_readwrite("covered_run", &LocalMapConfig::covered_run)
      .def_readwrite("robot_height", &LocalMapConfig::robot_height)
      .def_readwrite("step_height", &LocalMapConfig::step_height)
      .def_readwrite("drop_height", &LocalMapConfig::drop_height)
      .def_readwrite("max_slope", &LocalMapConfig::max_slope)
      .def_readwrite("obstacle_hold", &LocalMapConfig::obstacle_hold)
      .def_readwrite("min_recent_hits", &LocalMapConfig::min_recent_hits)
      .def_readwrite("confirmed_hold", &LocalMapConfig::confirmed_hold)
      .def_readwrite("confirmed_hits", &LocalMapConfig::confirmed_hits)
      .def_readwrite("evidence_time", &LocalMapConfig::evidence_time)
      .def_readwrite("noise_band", &LocalMapConfig::noise_band)
      .def_readwrite("min_share", &LocalMapConfig::min_share)
      .def_readwrite("near_step", &LocalMapConfig::near_step)
      .def_readwrite("near_hi", &LocalMapConfig::near_hi)
      .def_readwrite("near_margin", &LocalMapConfig::near_margin)
      .def_readwrite("static_reach", &LocalMapConfig::static_reach)
      .def_readwrite("cluster_gap", &LocalMapConfig::cluster_gap)
      .def_readwrite("min_cluster_points", &LocalMapConfig::min_cluster_points)
      .def_readwrite("min_moving_share", &LocalMapConfig::min_moving_share)
      .def_readwrite("min_object_height", &LocalMapConfig::min_object_height)
      .def_readwrite("max_object_size", &LocalMapConfig::max_object_size)
      .def_readwrite("association_gate", &LocalMapConfig::association_gate)
      .def_readwrite("usual_radius", &LocalMapConfig::usual_radius)
      .def_readwrite("track_accel", &LocalMapConfig::track_accel)
      .def_readwrite("track_noise", &LocalMapConfig::track_noise)
      .def_readwrite("track_surprise", &LocalMapConfig::track_surprise)
      .def_readwrite("track_timeout", &LocalMapConfig::track_timeout)
      .def_readwrite("confirm_hits", &LocalMapConfig::confirm_hits)
      .def_readwrite("moving_speed", &LocalMapConfig::moving_speed)
      .def_readwrite("turning_time", &LocalMapConfig::turning_time)
      .def_readwrite("blind_range", &LocalMapConfig::blind_range)
      .def_readwrite("blind_low", &LocalMapConfig::blind_low)
      .def_readwrite("blind_high", &LocalMapConfig::blind_high)
      .def_readwrite("blind_room", &LocalMapConfig::blind_room);

  py::class_<Track>(m, "Track")
      .def_readonly("id", &Track::id)
      .def_readonly("t", &Track::t)
      .def_readonly("position", &Track::p)
      .def_readonly("velocity", &Track::v)
      .def_readonly("covariance", &Track::P)
      .def_readonly("radius", &Track::radius)
      .def_readonly("z_min", &Track::z_min)
      .def_readonly("z_max", &Track::z_max)
      .def_readonly("hits", &Track::hits)
      .def_readonly("walks", &Track::walks)
      .def_readonly("first_seen", &Track::first_seen);

  py::class_<LocalMapStats>(m, "LocalMapStats")
      .def_readonly("points", &LocalMapStats::points)
      .def_readonly("dynamic_points", &LocalMapStats::dynamic_points)
      .def_readonly("voxels_touched", &LocalMapStats::voxels_touched)
      .def_readonly("cleared", &LocalMapStats::cleared)
      .def_readonly("tracks", &LocalMapStats::tracks)
      .def_readonly("ms_rays", &LocalMapStats::ms_rays)
      .def_readonly("ms_update", &LocalMapStats::ms_update)
      .def_readonly("ms_near", &LocalMapStats::ms_near)
      .def_readonly("ms_ground", &LocalMapStats::ms_ground)
      .def_readonly("ms_esdf", &LocalMapStats::ms_esdf)
      .def_readonly("ms_tracks", &LocalMapStats::ms_tracks)
      .def_readonly("ms_total", &LocalMapStats::ms_total);

  py::class_<LocalMap>(m, "LocalMap", "Rolling occupancy, moving objects and traversability around the robot")
      .def(py::init<const LocalMapConfig&>(), py::arg("config") = LocalMapConfig())
      .def("update",
           [](LocalMap& s, double t, CArray<float> xyz, const V3& origin, const V3& foot, std::optional<CArray<float>> near, const V3& lens) {
             check_xyz(xyz, "xyz");
             if (near) check_xyz(*near, "near");
             const float *p = xyz.data(), *q = near ? near->data() : nullptr;
             const size_t n = size_t(xyz.shape(0)), m = near ? size_t(near->shape(0)) : 0;
             py::gil_scoped_release nogil;
             return s.update(t, p, n, origin, foot, q, m, lens);
           },
           py::arg("t"), py::arg("xyz"), py::arg("origin"), py::arg("foot"), py::arg("near") = py::none(), py::arg("lens") = V3(V3::Zero()),
           "`near`: points of a depth camera at `lens`, both in the odometry frame like the others")
      .def("near_offset",
           [](const LocalMap& s, CArray<float> xyz, const V3& origin) {
             check_xyz(xyz, "xyz");
             const NearOffset o = s.near_offset(xyz.data(), size_t(xyz.shape(0)), origin);
             return py::make_tuple(o.pairs, o.height, o.slope_x, o.slope_y, o.rms);
           },
           py::arg("xyz"), py::arg("origin"), "(pairs, height, slope x, slope y, rms) of points above the ground that the LiDAR has seen")
      .def("assume_free", &LocalMap::assume_free, py::arg("x"), py::arg("y"), py::arg("radius"), py::arg("z"))
      .def("seed", [](LocalMap& s, CArray<float> xyz) {
             check_xyz(xyz, "xyz");
             s.seed(xyz.data(), size_t(xyz.shape(0)));
           })
      .def_property_readonly("grid_origin", &LocalMap::grid_origin)
      .def_property_readonly("config", &LocalMap::config)
      .def_property_readonly("state", [](const LocalMap& s) { return layer(s.state(), s.height(), s.width()); })
      .def_property_readonly("ground", [](const LocalMap& s) { return layer(s.ground(), s.height(), s.width()); })
      .def_property_readonly("esdf", [](const LocalMap& s) { return layer(s.esdf(), s.height(), s.width()); })
      .def_property_readonly("unknown_distance", [](const LocalMap& s) { return layer(s.unknown_distance(), s.height(), s.width()); })
      .def_property_readonly("tracks", &LocalMap::tracks)
      .def_property_readonly("dynamic_index", [](const LocalMap& s) { return vector_array(s.dynamic_index()); })
      .def_property_readonly("near_index", [](const LocalMap& s) { return vector_array(s.near_index()); })
      .def_property_readonly("blind_edges",
                             [](const LocalMap& s) {
                               const auto& v = s.blind_edges();
                               py::array_t<float> a({py::ssize_t(v.size() / 2), py::ssize_t(2)});
                               std::copy(v.begin(), v.end(), a.mutable_data());
                               return a;
                             })
      .def("take_cleared",
           [](LocalMap& s) {
             const auto v = s.take_cleared();
             py::array_t<int32_t> a({py::ssize_t(v.size() / 3), py::ssize_t(3)});
             if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(int32_t));
             return a;
           })
      .def("occupied_voxels", [](const LocalMap& s) {
        const auto v = s.occupied_voxels();
        py::array_t<float> a({py::ssize_t(v.size() / 4), py::ssize_t(4)});
        if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(float));
        return a;
      });

  m.def("distance_transform",
        [](CArray<uint8_t> mask) {
          if (mask.ndim() != 2) throw std::invalid_argument("mask must be 2D");
          std::vector<float> out;
          distance_transform(mask.data(), int(mask.shape(1)), int(mask.shape(0)), out);
          return layer(out, int(mask.shape(0)), int(mask.shape(1)));
        },
        "Exact distance in cells to the closest non-zero cell");

  m.def("depth_points",
        [](CArray<uint16_t> image, const M3& K, double scale, int block, double min_range, double max_range) {
          if (image.ndim() != 2) throw std::invalid_argument("image must be 2D");
          DepthConfig c;
          c.scale = scale, c.block = block, c.min_range = min_range, c.max_range = max_range;
          const uint16_t* p = image.data();
          const int w = int(image.shape(1)), h = int(image.shape(0));
          std::vector<V3f> out;
          {
            py::gil_scoped_release nogil;
            out = depth_points(p, w, h, K(0, 0), K(1, 1), K(0, 2), K(1, 2), c);
          }
          return points_array(out);
        },
        py::arg("image"), py::arg("K"), py::arg("scale") = DepthConfig().scale, py::arg("block") = DepthConfig().block,
        py::arg("min_range") = DepthConfig().min_range, py::arg("max_range") = DepthConfig().max_range,
        "At most one point per block of an undistorted depth picture, in the frame of the lens");
}

}  // namespace g1rt
