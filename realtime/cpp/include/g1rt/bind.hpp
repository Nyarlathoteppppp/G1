// Helpers shared by the binding units.
#pragma once
#include <pybind11/eigen.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstring>
#include <stdexcept>
#include <string>
#include <vector>

#include "g1rt/math.hpp"

namespace g1rt {
namespace py = pybind11;
template <class T>
using CArray = py::array_t<T, py::array::c_style | py::array::forcecast>;

inline Eigen::Matrix4d to_matrix(const SE3& T) {
  Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
  m.topLeftCorner<3, 3>() = T.R;
  m.topRightCorner<3, 1>() = T.p;
  return m;
}
inline SE3 from_matrix(const Eigen::Matrix4d& m) { return {m.topLeftCorner<3, 3>(), m.topRightCorner<3, 1>()}; }

inline py::array_t<float> points_array(const std::vector<V3f>& v) {
  py::array_t<float> a({py::ssize_t(v.size()), py::ssize_t(3)});
  if (!v.empty()) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(V3f));
  return a;
}
template <class T>
py::array_t<T> vector_array(const std::vector<T>& v) {
  return py::array_t<T>(py::ssize_t(v.size()), v.data());
}
inline void check_xyz(const CArray<float>& a, const char* name) {
  if (a.ndim() != 2 || a.shape(1) != 3) throw std::invalid_argument(std::string(name) + " must have shape (N, 3)");
}

void bind_scene(py::module_& m);
void bind_color_map(py::module_& m);
void bind_local_map(py::module_& m);
void bind_planner(py::module_& m);
void bind_pose_graph(py::module_& m);
}  // namespace g1rt
