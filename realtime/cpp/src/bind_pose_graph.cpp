#include "g1rt/bind.hpp"
#include "g1rt/pose_graph.hpp"

namespace g1rt {

void bind_pose_graph(py::module_& m) {
  py::class_<AlignConfig>(m, "AlignConfig")
      .def(py::init<>())
      .def_readwrite("max_iterations", &AlignConfig::max_iterations)
      .def_readwrite("gate_initial", &AlignConfig::gate_initial)
      .def_readwrite("gate_final", &AlignConfig::gate_final)
      .def_readwrite("huber", &AlignConfig::huber)
      .def_readwrite("inlier", &AlignConfig::inlier)
      .def_readwrite("leaf", &AlignConfig::leaf);

  py::class_<AlignResult>(m, "AlignResult")
      .def_readonly("converged", &AlignResult::converged)
      .def_property_readonly("T", [](const AlignResult& r) { return to_matrix(r.T); })
      .def_readonly("inlier_ratio", &AlignResult::inlier_ratio)
      .def_readonly("matched_ratio", &AlignResult::matched_ratio)
      .def_readonly("rmse", &AlignResult::rmse)
      .def_readonly("localizability", &AlignResult::localizability)
      .def_readonly("iterations", &AlignResult::iterations);

  py::class_<Submap>(m, "Submap", "Surfel map built from posed point clouds, used as a registration target")
      .def(py::init([](double base_voxel, int levels) {
             SurfelMapConfig c;
             c.base_voxel = base_voxel, c.levels = levels;
             return Submap(c);
           }),
           py::arg("base_voxel") = 0.25, py::arg("levels") = 3)
      .def("add",
           [](Submap& s, CArray<float> xyz, const Eigen::Matrix4d& T) {
             check_xyz(xyz, "xyz");
             const float* p = xyz.data();
             const size_t n = size_t(xyz.shape(0));
             const SE3 t = from_matrix(T);
             py::gil_scoped_release nogil;
             s.add(p, n, t);
           },
           py::arg("xyz"), py::arg("T") = Eigen::Matrix4d(Eigen::Matrix4d::Identity()))
      .def("align",
           [](const Submap& s, CArray<float> xyz, const Eigen::Matrix4d& T0, const AlignConfig& c) {
             check_xyz(xyz, "xyz");
             const float* p = xyz.data();
             const size_t n = size_t(xyz.shape(0));
             const SE3 t = from_matrix(T0);
             py::gil_scoped_release nogil;
             return s.align(p, n, t, c);
           },
           py::arg("xyz"), py::arg("T0"), py::arg("config") = AlignConfig())
      .def("__len__", &Submap::size);

  py::class_<GraphResult>(m, "GraphResult")
      .def_readonly("ok", &GraphResult::ok)
      .def_readonly("iterations", &GraphResult::iterations)
      .def_readonly("cost_before", &GraphResult::cost_before)
      .def_readonly("cost_after", &GraphResult::cost_after)
      .def_readonly("edge_weight", &GraphResult::edge_weight);

  m.def("optimize_pose_graph",
        [](const std::vector<Eigen::Matrix4d>& poses,
           const std::vector<std::tuple<int, int, Eigen::Matrix4d, double, double, bool>>& edges, double gravity_sigma, int iterations) {
          std::vector<SE3> X;
          for (const auto& p : poses) X.push_back(from_matrix(p));
          std::vector<PoseEdge> E;
          for (const auto& e : edges) {
            PoseEdge o;
            std::tie(o.i, o.j) = std::make_tuple(std::get<0>(e), std::get<1>(e));
            if (o.i < 0 || o.j < 0 || o.i >= int(X.size()) || o.j >= int(X.size()) || o.i == o.j)
              throw std::invalid_argument("edge index out of range");
            o.T_ij = from_matrix(std::get<2>(e));
            o.sigma_rot = std::get<3>(e), o.sigma_pos = std::get<4>(e), o.robust = std::get<5>(e);
            if (!(o.sigma_rot > 0 && o.sigma_pos > 0)) throw std::invalid_argument("edge sigmas must be positive");
            E.push_back(o);
          }
          GraphResult r;
          {
            py::gil_scoped_release nogil;
            r = optimize_pose_graph(X, E, gravity_sigma, iterations);
          }
          std::vector<Eigen::Matrix4d> out;
          for (const SE3& x : X) out.push_back(to_matrix(x));
          return py::make_tuple(out, r);
        },
        py::arg("poses"), py::arg("edges"), py::arg("gravity_sigma") = 0.01, py::arg("iterations") = 30,
        "edges: (i, j, T_i_j, sigma_rot, sigma_pos, robust). Node 0 is fixed. Returns (poses, result)");

  m.def("voxel_filter",
        [](CArray<float> xyz, double leaf) {
          check_xyz(xyz, "xyz");
          const float* p = xyz.data();
          std::vector<V3f> in, out;
          in.reserve(size_t(xyz.shape(0)));
          for (py::ssize_t i = 0; i < xyz.shape(0); ++i, p += 3) in.emplace_back(p[0], p[1], p[2]);
          voxel_filter(in, leaf, out);
          return points_array(out);
        },
        py::arg("xyz"), py::arg("leaf"));
}

}  // namespace g1rt
