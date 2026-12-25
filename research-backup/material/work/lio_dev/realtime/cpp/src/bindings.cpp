#include <atomic>
#include "g1rt/bind.hpp"
#include "g1rt/lio.hpp"

using namespace g1rt;
using FArray = CArray<float>;

namespace {

void bind_lio(py::module_& m) {
  py::class_<Box>(m, "Box").def(py::init([](const V3& lo, const V3& hi) { return Box{lo, hi}; }), py::arg("lo"), py::arg("hi"));

  py::class_<SurfelMapConfig>(m, "SurfelMapConfig")
      .def(py::init<>())
      .def_readwrite("base_voxel", &SurfelMapConfig::base_voxel)
      .def_readwrite("levels", &SurfelMapConfig::levels)
      .def_readwrite("max_thickness", &SurfelMapConfig::max_thickness)
      .def_readwrite("min_spread", &SurfelMapConfig::min_spread)
      .def_readwrite("min_points", &SurfelMapConfig::min_points)
      .def_readwrite("mature_points", &SurfelMapConfig::mature_points)
      .def_readwrite("contradiction_sigma", &SurfelMapConfig::contradiction_sigma)
      .def_readwrite("contradiction_points", &SurfelMapConfig::contradiction_points)
      .def_readwrite("plane_sigma_floor", &SurfelMapConfig::plane_sigma_floor)
      .def_readwrite("range_noise", &SurfelMapConfig::range_noise)
      .def_readwrite("slope_sigma_floor", &SurfelMapConfig::slope_sigma_floor)
      .def_readwrite("max_age", &SurfelMapConfig::max_age)
      .def_readwrite("max_range", &SurfelMapConfig::max_range)
      .def_readwrite("max_cells", &SurfelMapConfig::max_cells);

  py::class_<LioConfig>(m, "LioConfig")
      .def(py::init<>())
      .def_property("T_imu_lidar", [](const LioConfig& c) { return to_matrix(c.T_imu_lidar); },
                    [](LioConfig& c, const Eigen::Matrix4d& t) { c.T_imu_lidar = from_matrix(t); })
      .def_property("T_body_imu", [](const LioConfig& c) { return to_matrix(c.T_body_imu); },
                    [](LioConfig& c, const Eigen::Matrix4d& t) { c.T_body_imu = from_matrix(t); })
      .def_readwrite("lidar_time_offset", &LioConfig::lidar_time_offset)
      .def_readwrite("gyro_noise", &LioConfig::gyro_noise)
      .def_readwrite("accel_noise", &LioConfig::accel_noise)
      .def_readwrite("gyro_bias_walk", &LioConfig::gyro_bias_walk)
      .def_readwrite("accel_bias_walk", &LioConfig::accel_bias_walk)
      .def_readwrite("accel_limit", &LioConfig::accel_limit)
      .def_readwrite("accel_clip_noise", &LioConfig::accel_clip_noise)
      .def_readwrite("range_noise", &LioConfig::range_noise)
      .def_readwrite("bearing_noise", &LioConfig::bearing_noise)
      .def_readwrite("information_scale", &LioConfig::information_scale)
      .def_readwrite("min_range", &LioConfig::min_range)
      .def_readwrite("max_range", &LioConfig::max_range)
      .def_readwrite("match_leaf", &LioConfig::match_leaf)
      .def_readwrite("map_leaf", &LioConfig::map_leaf)
      .def_readwrite("profile_step", &LioConfig::profile_step)
      .def_readwrite("profile_rise", &LioConfig::profile_rise)
      .def_readwrite("profile_spread", &LioConfig::profile_spread)
      .def_readwrite("profile_known", &LioConfig::profile_known)
      .def_readwrite("x_mode", &LioConfig::x_mode)
      .def_readwrite("x_dispute_ratio", &LioConfig::x_dispute_ratio)
      .def_readwrite("x_window", &LioConfig::x_window)
      .def_readwrite("x_floor", &LioConfig::x_floor)
      .def_readwrite("x_tilt", &LioConfig::x_tilt)
      .def_readwrite("dispute_speed", &LioConfig::dispute_speed)
      .def_readwrite("dispute_share", &LioConfig::dispute_share)
      .def_readwrite("dispute_time", &LioConfig::dispute_time)
      .def_readwrite("max_match_points", &LioConfig::max_match_points)
      .def_readwrite("max_iterations", &LioConfig::max_iterations)
      .def_readwrite("gate_initial", &LioConfig::gate_initial)
      .def_readwrite("gate_final", &LioConfig::gate_final)
      .def_readwrite("huber", &LioConfig::huber)
      .def_readwrite("threads", &LioConfig::threads)
      .def_readwrite("degeneracy_ratio", &LioConfig::degeneracy_ratio)
      .def_readwrite("degeneracy_sigma", &LioConfig::degeneracy_sigma)
      .def_readwrite("degeneracy_kept", &LioConfig::degeneracy_kept)
      .def_readwrite("gyro_bias", &LioConfig::gyro_bias)
      .def_readwrite("accel_bias", &LioConfig::accel_bias)
      .def_readwrite("accel_bias_sigma", &LioConfig::accel_bias_sigma)
      .def_readwrite("standstill_sigma", &LioConfig::standstill_sigma)
      .def_readwrite("blind_axis", &LioConfig::blind_axis)
      .def_readwrite("max_weak_correction", &LioConfig::max_weak_correction)
      .def_readwrite("max_correction", &LioConfig::max_correction)
      .def_readwrite("init_time", &LioConfig::init_time)
      .def_readwrite("level_gravity_sigma", &LioConfig::level_gravity_sigma)
      .def_readwrite("level_min_time", &LioConfig::level_min_time)
      .def_readwrite("level_max_time", &LioConfig::level_max_time)
      .def_readwrite("level_scans", &LioConfig::level_scans)
      .def_readwrite("history_seconds", &LioConfig::history_seconds)
      .def_readwrite("prune_every", &LioConfig::prune_every)
      .def_readwrite("undistort", &LioConfig::undistort)
      .def_readwrite("self_filter", &LioConfig::self_filter)
      .def_readwrite("map", &LioConfig::map);

  py::class_<LioResult>(m, "LioResult")
      .def_readonly("ok", &LioResult::ok)
      .def_readonly("levelled", &LioResult::levelled)
      .def_readonly("just_levelled", &LioResult::just_levelled)
      .def_readonly("t", &LioResult::t)
      .def_property_readonly("T_world_imu", [](const LioResult& r) { return to_matrix(r.T_world_imu); })
      .def_readonly("velocity", &LioResult::velocity)
      .def_readonly("gyro_bias", &LioResult::gyro_bias)
      .def_readonly("accel_bias", &LioResult::accel_bias)
      .def_readonly("gravity", &LioResult::gravity)
      .def_readonly("pose_cov", &LioResult::pose_cov)
      .def_readonly("points_in", &LioResult::points_in)
      .def_readonly("points_valid", &LioResult::points_valid)
      .def_readonly("points_match", &LioResult::points_match)
      .def_readonly("matched", &LioResult::matched)
      .def_readonly("iterations", &LioResult::iterations)
      .def_readonly("clipped_imu", &LioResult::clipped_imu)
      .def_readonly("residual_rms", &LioResult::residual_rms)
      .def_readonly("normalized_rms", &LioResult::normalized_rms)
      .def_readonly("localizability", &LioResult::localizability)
      .def_readonly("information_ratio", &LioResult::information_ratio)
      .def_readonly("weak_directions", &LioResult::weak_directions)
      .def_readonly("dispute", &LioResult::dispute)
      .def_readonly("disputed", &LioResult::disputed)
      .def_readonly("conflict", &LioResult::conflict)
      .def_readonly("rejected", &LioResult::rejected)
      .def_readonly("imu_gap", &LioResult::imu_gap)
      .def_readonly("ignored_directions", &LioResult::ignored_directions)
      .def_readonly("kept_information", &LioResult::kept_information)
      .def_readonly("weak_direction", &LioResult::weak_direction)
      .def_readonly("position_sigma", &LioResult::position_sigma)
      .def_readonly("profiles", &LioResult::profiles)
      .def_property_readonly("profile", [](const LioResult& r) {
        py::array_t<double> a({py::ssize_t(r.profile.size()), py::ssize_t(16)});
        for (size_t i = 0; i < r.profile.size(); ++i) std::copy(r.profile[i].begin(), r.profile[i].end(), a.mutable_data(py::ssize_t(i), 0));
        return a;
      })
      .def_readonly("profiles_used", &LioResult::profiles_used)
      .def_readonly("ms_propagate", &LioResult::ms_propagate)
      .def_readonly("ms_undistort", &LioResult::ms_undistort)
      .def_readonly("ms_match", &LioResult::ms_match)
      .def_readonly("ms_map", &LioResult::ms_map)
      .def_readonly("ms_total", &LioResult::ms_total)
      .def_readonly("map_cells", &LioResult::map_cells)
      .def_readonly("map_bytes", &LioResult::map_bytes);

  py::class_<Lio>(m, "Lio")
      .def(py::init<const LioConfig&>(), py::arg("config"))
      .def("add_imu", &Lio::add_imu, py::arg("t"), py::arg("gyro"), py::arg("accel"))
      .def("add_imu_batch",
           [](Lio& s, py::array_t<double, py::array::c_style | py::array::forcecast> a) {
             if (a.ndim() != 2 || a.shape(1) != 7) throw std::invalid_argument("expected rows (t, wx, wy, wz, ax, ay, az)");
             const double* d = a.data();
             for (py::ssize_t i = 0; i < a.shape(0); ++i, d += 7) s.add_imu(d[0], V3(d[1], d[2], d[3]), V3(d[4], d[5], d[6]));
           })
      .def("add_velocity", &Lio::add_velocity, py::arg("t"), py::arg("v_imu"), py::arg("sigma"),
           "Velocity of the IMU in the IMU frame from leg odometry; bounds drift where LiDAR sees no structure")
      .def("process",
           [](Lio& s, double t0, double t_end, FArray xyz, FArray rel_time) {
             check_xyz(xyz, "xyz");
             if (rel_time.size() != xyz.shape(0)) throw std::invalid_argument("rel_time must have one entry per point");
             const float *p = xyz.data(), *t = rel_time.data();
             const size_t n = size_t(xyz.shape(0));
             py::gil_scoped_release nogil;
             return s.process(t0, t_end, p, t, n);
           },
           py::arg("t0"), py::arg("t_end"), py::arg("xyz"), py::arg("rel_time"))
      .def("pose_at",
           [](const Lio& s, double t) -> py::object {
             SE3 T;
             if (!s.pose_at(t, T)) return py::none();
             return py::cast(to_matrix(T));
           })
      .def("state_at",
           [](const Lio& s, double t) -> py::object {
             NavState x;
             V3 w;
             double age;
             if (!s.state_at(t, x, w, age)) return py::none();
             return py::make_tuple(to_matrix(SE3(x.R, x.p)), x.v, w, age);
           },
           "Returns (T_world_imu, world velocity, body rate, age beyond the last registration) or None")
      .def("history_after",
           [](const Lio& s, double t) {
             const auto v = s.history_after(t);
             py::array_t<double> a({py::ssize_t(v.size()), py::ssize_t(14)});
             if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(v[0]));
             return a;
           },
           py::arg("t"), "Rows (t, quaternion xyzw, position, world velocity, body rate) of the estimated states after t")
      .def("last_points_imu", [](const Lio& s) { return points_array(s.last_points_imu()); })
      .def("last_point_index",
           [](const Lio& s) {
             const auto& v = s.last_point_index();
             return py::array_t<int32_t>(py::ssize_t(v.size()), v.data());
           })
      .def("last_significant",
           [](const Lio& s) {
             const auto& v = s.last_significant();
             py::array_t<float> a({py::ssize_t(v.size()), py::ssize_t(9)});
             if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(v[0]));
             return a;
           },
           "Points that hold information in the weakest direction: x y z nx ny nz level significance information")
      .def("map_planes",
           [](const Lio& s) {
             const auto v = s.map().export_planes();
             py::array_t<float> a({py::ssize_t(v.size()), py::ssize_t(12)});
             if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(v[0]));
             return a;
           },
           "Planar surfels: x y z nx ny nz thickness count level, predicted standard deviation of nx ny nz")
      .def("reset_pose", [](Lio& s, const Eigen::Matrix4d& T, double sr, double sp) { s.reset_pose(from_matrix(T), sr, sp); },
           py::arg("T_world_imu"), py::arg("sigma_rot") = 0.05, py::arg("sigma_pos") = 0.1)
      .def_property_readonly("initialized", &Lio::initialized)
      .def_property_readonly("last_time", &Lio::last_time)
      .def_property_readonly("covariance", [](const Lio& s) { return s.covariance(); });
}

}  // namespace

PYBIND11_MODULE(_core, m) {
  m.def("fence", [] { std::atomic_thread_fence(std::memory_order_seq_cst); },
        "Full memory barrier, needed by the shared-memory channels on weakly ordered CPUs such as the Jetson.");
  m.doc() = "Real-time LiDAR-inertial-RGB mapping and navigation core for a walking robot";
  bind_lio(m);
  bind_scene(m);
  bind_color_map(m);
  bind_local_map(m);
  bind_planner(m);
  bind_pose_graph(m);
}
