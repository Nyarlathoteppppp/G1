#include "g1rt/bind.hpp"
#include "g1rt/color_map.hpp"

namespace g1rt {
namespace {

py::dict to_dict(const ColorMap::Extract& e) {
  const py::ssize_t n = py::ssize_t(e.info.size());
  py::dict d;
  auto rows = [&](const std::vector<float>& v) {
    py::array_t<float> a({n, py::ssize_t(3)});
    if (n) std::memcpy(a.mutable_data(), v.data(), v.size() * sizeof(float));
    return a;
  };
  d["xyz"] = rows(e.xyz);
  d["rgb"] = rows(e.rgb);
  d["info"] = vector_array(e.info);
  d["deviation"] = vector_array(e.deviation);
  d["hits"] = vector_array(e.hits);
  d["views"] = vector_array(e.views);
  d["owner"] = vector_array(e.owner);
  d["last_hit"] = vector_array(e.last_hit);
  return d;
}

Camera make_camera(const std::string& model, int w, int h, const M3& K, const std::vector<double>& D) {
  Camera c;
  if (model == "pinhole" || model == "none") c.model = Distortion::kNone;
  else if (model == "radtan" || model == "plumb_bob") c.model = Distortion::kRadTan;
  else if (model == "equidistant" || model == "fisheye") c.model = Distortion::kEquidistant;
  else throw std::invalid_argument("unknown distortion model: " + model);
  c.width = w, c.height = h;
  c.fx = float(K(0, 0)), c.fy = float(K(1, 1)), c.cx = float(K(0, 2)), c.cy = float(K(1, 2));
  for (size_t i = 0; i < D.size() && i < 5; ++i) c.d[i] = float(D[i]);
  c.finalize();
  return c;
}

Frame make_frame(const CArray<uint8_t>& image, const Camera& cam, const Eigen::Matrix4d& T, const V3& w, const V3& v,
                 double exposure, double readout, double brightness, int camera_id) {
  if (camera_id < 0 || camera_id > 15) throw std::invalid_argument("camera_id must be 0..15");
  if (image.ndim() != 3 || image.shape(2) != 3) throw std::invalid_argument("image must be (H, W, 3) uint8");
  if (image.shape(0) != cam.height || image.shape(1) != cam.width)
    throw std::invalid_argument("image size does not match the camera model");
  Frame f;
  f.bgr = image.data();
  f.stride = int(image.shape(1) * 3);
  f.camera = cam;
  f.T_map_cam = from_matrix(T);
  f.omega = w, f.velocity = v, f.exposure = exposure, f.readout = readout;
  f.brightness = brightness, f.camera_id = camera_id;
  return f;
}
}  // namespace

void bind_color_map(py::module_& m) {
  py::class_<Camera>(m, "Camera")
      .def(py::init(&make_camera), py::arg("model"), py::arg("width"), py::arg("height"), py::arg("K"),
           py::arg("D") = std::vector<double>{})
      .def_readonly("width", &Camera::width)
      .def_readonly("height", &Camera::height)
      .def_readonly("max_angle", &Camera::max_angle)
      .def("project",
           [](const Camera& c, CArray<float> p) {
             check_xyz(p, "points");
             const py::ssize_t n = p.shape(0);
             py::array_t<float> uv({n, py::ssize_t(2)});
             const float* q = p.data();
             float* o = uv.mutable_data();
             for (py::ssize_t i = 0; i < n; ++i) {
               float u, v;
               const bool ok = c.project(V3f(q[3 * i], q[3 * i + 1], q[3 * i + 2]), u, v);
               o[2 * i] = ok ? u : std::numeric_limits<float>::quiet_NaN();
               o[2 * i + 1] = ok ? v : std::numeric_limits<float>::quiet_NaN();
             }
             return uv;
           },
           "Projects camera-frame points; points that are not imaged become NaN");

  py::class_<ColorMapConfig>(m, "ColorMapConfig")
      .def(py::init<>())
      .def_readwrite("voxel", &ColorMapConfig::voxel)
      .def_readwrite("max_color_range", &ColorMapConfig::max_color_range)
      .def_readwrite("min_depth", &ColorMapConfig::min_depth)
      .def_readwrite("occlusion_margin", &ColorMapConfig::occlusion_margin)
      .def_readwrite("occlusion_slope", &ColorMapConfig::occlusion_slope)
      .def_readwrite("zbuffer_shrink", &ColorMapConfig::zbuffer_shrink)
      .def_readwrite("min_hits", &ColorMapConfig::min_hits)
      .def_readwrite("time_sigma", &ColorMapConfig::time_sigma)
      .def_readwrite("exposure", &ColorMapConfig::exposure)
      .def_readwrite("rotation_sigma", &ColorMapConfig::rotation_sigma)
      .def_readwrite("translation_sigma", &ColorMapConfig::translation_sigma)
      .def_readwrite("photometric_sigma", &ColorMapConfig::photometric_sigma)
      .def_readwrite("motion_weighting", &ColorMapConfig::motion_weighting)
      .def_readwrite("exposure_compensation", &ColorMapConfig::exposure_compensation)
      .def_readwrite("vignetting", &ColorMapConfig::vignetting)
      .def_readwrite("vignetting_prior", &ColorMapConfig::vignetting_prior)
      .def_readwrite("gain_leak", &ColorMapConfig::gain_leak)
      .def_readwrite("gain_leak_known", &ColorMapConfig::gain_leak_known)
      .def_readwrite("process_variance", &ColorMapConfig::process_variance)
      .def_readwrite("calibration_samples", &ColorMapConfig::calibration_samples)
      .def_readwrite("outlier_sigma", &ColorMapConfig::outlier_sigma);

  py::class_<FrameStats>(m, "FrameStats")
      .def_readonly("candidates", &FrameStats::candidates)
      .def_readonly("projected", &FrameStats::projected)
      .def_readonly("visible", &FrameStats::visible)
      .def_readonly("updated", &FrameStats::updated)
      .def_readonly("first_views", &FrameStats::first_views)
      .def_property_readonly("gain", [](const FrameStats& s) { return V3f(s.gain[0], s.gain[1], s.gain[2]); })
      .def_readonly("gain_samples", &FrameStats::gain_samples)
      .def_readonly("sigma_px_median", &FrameStats::sigma_px_median)
      .def_readonly("residual_median", &FrameStats::residual_median)
      .def_readonly("ms_cull", &FrameStats::ms_cull)
      .def_readonly("ms_depth", &FrameStats::ms_depth)
      .def_readonly("ms_color", &FrameStats::ms_color)
      .def_readonly("ms_total", &FrameStats::ms_total);

  py::class_<ColorMap>(m, "ColorMap", "Persistent coloured voxel map")
      .def(py::init<const ColorMapConfig&>(), py::arg("config") = ColorMapConfig())
      .def("insert",
           [](ColorMap& s, CArray<float> xyz, int owner, uint32_t scan) {
             check_xyz(xyz, "xyz");
             if (owner < 0 || owner > 65535) throw std::invalid_argument("owner must fit in 16 bits");
             const float* p = xyz.data();
             const size_t n = size_t(xyz.shape(0));
             py::gil_scoped_release nogil;
             s.insert(p, n, uint16_t(owner), scan);
           },
           py::arg("xyz"), py::arg("owner"), py::arg("scan"))
      .def("erase_cells",
           [](ColorMap& s, CArray<int32_t> ijk, double cell, uint32_t keep_from) {
             if (ijk.size() && (ijk.ndim() != 2 || ijk.shape(1) != 3)) throw std::invalid_argument("cells must have shape (N, 3)");
             return s.erase_cells(ijk.data(), size_t(ijk.size() / 3), cell, keep_from);
           },
           py::arg("cells"), py::arg("cell"), py::arg("keep_from"))
      .def("integrate",
           [](ColorMap& s, CArray<uint8_t> image, const Camera& cam, const Eigen::Matrix4d& T, const V3& w, const V3& v,
              double exposure, double readout, double brightness, int camera_id) {
             const Frame f = make_frame(image, cam, T, w, v, exposure, readout, brightness, camera_id);
             py::gil_scoped_release nogil;
             return s.integrate(f);
           },
           py::arg("image"), py::arg("camera"), py::arg("T_map_cam"), py::arg("omega") = V3(V3::Zero()),
           py::arg("velocity") = V3(V3::Zero()), py::arg("exposure") = 0.0, py::arg("readout") = 0.0,
           py::arg("brightness") = 0.0, py::arg("camera_id") = 0)
      .def("evaluate",
           [](ColorMap& s, CArray<uint8_t> image, const Camera& cam, const Eigen::Matrix4d& T, const V3& w, const V3& v,
              double exposure, double readout, double brightness, int camera_id) {
             const Frame f = make_frame(image, cam, T, w, v, exposure, readout, brightness, camera_id);
             std::vector<FrameSample> e;
             FrameStats st;
             {
               py::gil_scoped_release nogil;
               st = s.evaluate(f, e);
             }
             const py::ssize_t n = py::ssize_t(e.size());
             py::array_t<float> a({n, py::ssize_t(11)});
             float* o = a.mutable_data();
             for (const FrameSample& x : e) {
               const float r[11] = {x.u, x.v, x.depth, x.predicted[0], x.predicted[1], x.predicted[2],
                                    x.observed[0], x.observed[1], x.observed[2], x.sigma_px, float(x.views)};
               std::memcpy(o, r, sizeof(r));
               o += 11;
             }
             return py::make_tuple(st, a);
           },
           py::arg("image"), py::arg("camera"), py::arg("T_map_cam"), py::arg("omega") = V3(V3::Zero()),
           py::arg("velocity") = V3(V3::Zero()), py::arg("exposure") = 0.0, py::arg("readout") = 0.0,
           py::arg("brightness") = 0.0, py::arg("camera_id") = 0,
           "Compares the map with a frame without changing it. Rows: u v depth predicted_rgb observed_rgb sigma_px views")
      .def("reanchor",
           [](ColorMap& s, const std::vector<Eigen::Matrix4d>& T) {
             std::vector<SE3> c;
             c.reserve(T.size());
             for (const auto& t : T) c.push_back(from_matrix(t));
             py::gil_scoped_release nogil;
             s.reanchor(c);
           },
           py::arg("corrections"), "corrections[k] = T_new * inv(T_old) of keyframe k")
      .def("extract",
           [](const ColorMap& s, uint64_t since, int min_hits) {
             ColorMap::Extract e;
             s.extract(e, since, min_hits);
             return to_dict(e);
           },
           py::arg("since") = 0, py::arg("min_hits") = 1)
      .def("changed_blocks", [](const ColorMap& s, uint64_t since) { return vector_array(s.changed_blocks(since)); }, py::arg("since"))
      .def("extract_block",
           [](const ColorMap& s, uint64_t key, int min_hits) {
             ColorMap::Extract e;
             s.extract_block(key, e, min_hits);
             return to_dict(e);
           },
           py::arg("key"), py::arg("min_hits") = 1)
      .def("load",
           [](ColorMap& s, CArray<float> xyz, CArray<float> rgb, CArray<float> info, CArray<int32_t> hits, CArray<int32_t> views,
              CArray<int32_t> owner) {
             check_xyz(xyz, "xyz");
             check_xyz(rgb, "rgb");
             const size_t n = size_t(xyz.shape(0));
             if (size_t(info.size()) != n || size_t(hits.size()) != n || size_t(views.size()) != n || size_t(owner.size()) != n)
               throw std::invalid_argument("all arrays must have the same length");
             s.load(xyz.data(), rgb.data(), info.data(), hits.data(), views.data(), owner.data(), n);
           },
           py::arg("xyz"), py::arg("rgb"), py::arg("info"), py::arg("hits"), py::arg("views"), py::arg("owner"))
      .def("sees", &ColorMap::sees, py::arg("eye"), py::arg("point"), py::arg("stop_short") = 0.35, py::arg("min_hits") = 2,
           "Whether nothing solid lies between the two points; the last stop_short metres are not checked")
      .def("first_solid",
           [](const ColorMap& s, const V3& eye, CArray<float> xyz, double stop_short, int min_hits) {
             check_xyz(xyz, "points");
             const py::ssize_t n = xyz.shape(0);
             py::array_t<float> out(n);
             const float* p = xyz.data();
             float* o = out.mutable_data();
             {
               py::gil_scoped_release nogil;
               for (py::ssize_t i = 0; i < n; ++i) o[i] = float(s.first_solid(eye, V3(p[3 * i], p[3 * i + 1], p[3 * i + 2]), stop_short, min_hits));
             }
             return out;
           },
           py::arg("eye"), py::arg("points"), py::arg("stop_short") = 0.35, py::arg("min_hits") = 2,
           "Distance from eye to the first occupied voxel on the way to every point, -1 where the line is free")
      .def("evict",
           [](ColorMap& s, const V3& c, double r) {
             ColorMap::Extract e;
             s.evict(c, r, e);
             return to_dict(e);
           },
           py::arg("center"), py::arg("radius"))
      .def("colored", &ColorMap::colored, py::arg("min_views") = 1)
      .def("photometry",
           [](const ColorMap& s, int camera_id) {
             const Photometry& p = s.photometry(camera_id);
             return py::make_tuple(V3f(p.gain[0], p.gain[1], p.gain[2]), p.a, p.samples);
           },
           py::arg("camera_id") = 0, "Exposure gain (rgb), lens shading coefficients and effective sample count")
      .def("calibration_sums",
           [](ColorMap& s, bool reset) {
             const CalibrationSums c = s.calibration();
             if (reset) s.reset_calibration();
             return py::make_tuple(c.H, c.b, c.cost, c.count);
           },
           py::arg("reset") = true, "Normal equations (H, b, cost, count) for [dtheta drho dt readout] of the camera")
      .def_property_readonly("version", &ColorMap::version)
      .def_property_readonly("blocks", &ColorMap::blocks)
      .def_property_readonly("bytes", &ColorMap::bytes)
      .def_property_readonly("block_size", &ColorMap::block_size)
      .def_property_readonly("config", [](ColorMap& s) -> ColorMapConfig& { return s.config(); }, py::return_value_policy::reference_internal)
      .def("__len__", &ColorMap::size);
}

}  // namespace g1rt
