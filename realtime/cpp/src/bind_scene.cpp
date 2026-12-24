#include <omp.h>

#include "g1rt/bind.hpp"
#include "g1rt/scene.hpp"

namespace g1rt {

void bind_scene(py::module_& m) {
  py::class_<Scene>(m, "Scene", "Ray-cast world with exact geometry and albedo")
      .def(py::init<>())
      .def("add_box",
           [](Scene& s, const V3f& center, const V3f& size, const M3f& R, const V3f& a, const V3f& b, float checker,
              float noise, int id, bool dynamic, float specular) {
             Primitive p;
             p.shape = 0;
             p.c = center, p.half = 0.5f * size, p.R = R, p.color_a = a, p.color_b = b, p.checker = checker;
             p.noise = noise, p.id = id, p.dynamic = dynamic, p.specular = specular;
             return s.add(p);
           },
           py::arg("center"), py::arg("size"), py::arg("R") = M3f(M3f::Identity()), py::arg("color_a") = V3f(0.7f, 0.7f, 0.7f),
           py::arg("color_b") = V3f(0.5f, 0.5f, 0.5f), py::arg("checker") = 0.5f, py::arg("noise") = 0.15f, py::arg("id") = 0,
           py::arg("dynamic") = false, py::arg("specular") = 0.f)
      .def("add_cylinder",
           [](Scene& s, const V3f& center, float radius, float height, const V3f& a, const V3f& b, float checker, float noise,
              int id, bool dynamic) {
             Primitive p;
             p.shape = 1;
             p.c = center, p.half = V3f(radius, radius, 0.5f * height), p.color_a = a, p.color_b = b, p.checker = checker;
             p.noise = noise, p.id = id, p.dynamic = dynamic;
             return s.add(p);
           },
           py::arg("center"), py::arg("radius"), py::arg("height"), py::arg("color_a") = V3f(0.7f, 0.3f, 0.3f),
           py::arg("color_b") = V3f(0.3f, 0.3f, 0.7f), py::arg("checker") = 0.3f, py::arg("noise") = 0.1f, py::arg("id") = 0,
           py::arg("dynamic") = false)
      .def("move", [](Scene& s, int i, const V3f& c, const M3f& R) { s.move(i, c, R); }, py::arg("index"), py::arg("center"),
           py::arg("R") = M3f(M3f::Identity()))
      .def("set_active", &Scene::set_active)
      .def("__len__", &Scene::size)
      .def(
          "cast",
          [](Scene& s, CArray<float> origins, CArray<float> dirs, float max_range, int threads) {
            check_xyz(origins, "origins");
            check_xyz(dirs, "dirs");
            const py::ssize_t n = dirs.shape(0);
            const bool single = origins.shape(0) == 1;
            if (!single && origins.shape(0) != n) throw std::invalid_argument("origins must have 1 or N rows");
            py::array_t<float> range(n), normal({n, py::ssize_t(3)});
            py::array_t<int32_t> prim(n);
            const float *o = origins.data(), *d = dirs.data();
            float *r = range.mutable_data(), *nn = normal.mutable_data();
            int32_t* q = prim.mutable_data();
            {
              py::gil_scoped_release nogil;
              s.build();
#pragma omp parallel for num_threads(threads) schedule(static)
              for (py::ssize_t i = 0; i < n; ++i) {
                const float* oi = single ? o : o + 3 * i;
                const Hit h = s.cast(V3f(oi[0], oi[1], oi[2]), V3f(d[3 * i], d[3 * i + 1], d[3 * i + 2]), max_range);
                r[i] = h.t;
                q[i] = h.prim < 0 ? -1 : h.prim;
                for (int k = 0; k < 3; ++k) nn[3 * i + k] = h.normal[k];
              }
            }
            return py::make_tuple(range, prim, normal);
          },
          py::arg("origins"), py::arg("dirs"), py::arg("max_range") = 70.f, py::arg("threads") = 1,
          "Returns (range, primitive index, normal); misses have infinite range and index -1")
      .def(
          "render",
          [](Scene& s, CArray<float> rays, CArray<float> poses, int width, int height, float gain, float max_range, int threads,
             int samples) {
            // rays: (H*W, 3) unit rays in the camera frame; poses: (H, 3, 4) world_from_camera per row,
            // which models a rolling shutter (repeat one pose for a global shutter).
            if (rays.size() != py::ssize_t(width) * height * 3) throw std::invalid_argument("rays must have H*W rows");
            if (poses.size() != py::ssize_t(height) * 12) throw std::invalid_argument("poses must be (H, 3, 4)");
            py::array_t<uint8_t> image({py::ssize_t(height), py::ssize_t(width), py::ssize_t(3)});
            py::array_t<float> depth({py::ssize_t(height), py::ssize_t(width)});
            const float *ray = rays.data(), *ps = poses.data();
            uint8_t* im = image.mutable_data();
            float* dep = depth.mutable_data();
            (void)samples;
            {
              py::gil_scoped_release nogil;
              s.build();
#pragma omp parallel for num_threads(threads) schedule(dynamic, 8)
              for (int v = 0; v < height; ++v) {
                Eigen::Map<const Eigen::Matrix<float, 3, 4, Eigen::RowMajor>> T(ps + 12 * v);
                const M3f R = T.leftCols<3>();
                const V3f o = T.col(3);
                for (int u = 0; u < width; ++u) {
                  const size_t i = size_t(v) * size_t(width) + size_t(u);
                  const V3f c(ray[3 * i], ray[3 * i + 1], ray[3 * i + 2]);
                  const V3f d = R * c;
                  const Hit h = s.cast(o, d, max_range);
                  V3f rgb(0.05f, 0.06f, 0.08f);
                  dep[i] = 0.f;
                  if (h.prim >= 0) {
                    rgb = s.shade(h, o, d);
                    dep[i] = h.t * c.z();
                  }
                  for (int k = 0; k < 3; ++k) {
                    const float x = std::min(1.f, std::max(0.f, rgb[k] * gain));
                    const float g = x <= 0.0031308f ? 12.92f * x : 1.055f * std::pow(x, 1.f / 2.4f) - 0.055f;
                    im[3 * i + 2 - k] = uint8_t(g * 255.f + 0.5f);  // BGR
                  }
                }
              }
            }
            return py::make_tuple(image, depth);
          },
          py::arg("rays"), py::arg("poses"), py::arg("width"), py::arg("height"), py::arg("gain") = 1.f,
          py::arg("max_range") = 60.f, py::arg("threads") = 1, py::arg("samples") = 1,
          "Returns (BGR image, metric z-depth) with one pose per image row")
      .def(
          "albedo",
          [](const Scene& s, CArray<float> pts, CArray<int32_t> prim, CArray<float> normals) {
            check_xyz(pts, "points");
            check_xyz(normals, "normals");
            const py::ssize_t n = pts.shape(0);
            py::array_t<float> out({n, py::ssize_t(3)});
            const float *p = pts.data(), *nn = normals.data();
            const int32_t* q = prim.data();
            float* o = out.mutable_data();
            for (py::ssize_t i = 0; i < n; ++i) {
              const V3f c = q[i] < 0 ? V3f(V3f::Zero())
                                     : s.albedo(q[i], V3f(p[3 * i], p[3 * i + 1], p[3 * i + 2]), V3f(nn[3 * i], nn[3 * i + 1], nn[3 * i + 2]));
              for (int k = 0; k < 3; ++k) o[3 * i + k] = c[k];
            }
            return out;
          },
          py::arg("points"), py::arg("primitive"), py::arg("normals"));
}

}  // namespace g1rt
