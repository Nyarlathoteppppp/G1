#include <limits>
#include <optional>

#include "g1rt/bind.hpp"
#include "planner2.hpp"

namespace g1rt {
namespace {
using Rows = Eigen::Matrix<double, Eigen::Dynamic, 2, Eigen::RowMajor>;

// Keeps the arrays alive while a view of them is used.
struct Grid {
  CArray<uint8_t> state;
  CArray<float> esdf;
  double cell;
  Eigen::Vector2d origin;
  GridView view() const {
    GridView g;
    g.h = int(state.shape(0)), g.w = int(state.shape(1)), g.cell = cell, g.origin = origin;
    g.state = state.data(), g.esdf = esdf.data();
    return g;
  }
};

Rows to_rows(const std::vector<V2>& v) {
  Rows r(Eigen::Index(v.size()), 2);
  for (size_t i = 0; i < v.size(); ++i) r.row(Eigen::Index(i)) = v[i].transpose();
  return r;
}
std::vector<V2> from_rows(const Rows& r) {
  std::vector<V2> v;
  for (Eigen::Index i = 0; i < r.rows(); ++i) v.emplace_back(r(i, 0), r(i, 1));
  return v;
}
}  // namespace

void bind_planner(py::module_& m) {
  py::class_<Grid>(m, "Grid", "2D navigation layers, row-major [y][x]; origin is the lower corner of cell (0, 0)")
      .def(py::init([](CArray<uint8_t> s, CArray<float> e, double cell, const Eigen::Vector2d& o) {
             if (s.ndim() != 2 || e.ndim() != 2 || s.shape(0) != e.shape(0) || s.shape(1) != e.shape(1))
               throw std::invalid_argument("state and esdf must be 2D arrays of the same shape");
             if (!(cell > 0)) throw std::invalid_argument("cell must be positive");
             return Grid{s, e, cell, o};
           }),
           py::arg("state"), py::arg("esdf"), py::arg("cell"), py::arg("origin"));

  py::class_<GridPlannerConfig>(m, "GridPlannerConfig")
      .def(py::init<>())
      .def_readwrite("inscribed", &GridPlannerConfig::inscribed)
      .def_readwrite("comfortable", &GridPlannerConfig::comfortable)
      .def_readwrite("clearance_weight", &GridPlannerConfig::clearance_weight)
      .def_readwrite("unknown_cost", &GridPlannerConfig::unknown_cost)
      .def_readwrite("allow_unknown", &GridPlannerConfig::allow_unknown)
      .def_readwrite("escape_radius", &GridPlannerConfig::escape_radius);

  py::class_<PathResult>(m, "PathResult")
      .def_readonly("ok", &PathResult::ok)
      .def_readonly("goal_blocked", &PathResult::goal_blocked)
      .def_readonly("cost", &PathResult::cost)
      .def_readonly("length", &PathResult::length)
      .def_readonly("goal_used", &PathResult::goal_used)
      .def_readonly("expanded", &PathResult::expanded)
      .def_readonly("ms", &PathResult::ms)
      .def_property_readonly("path", [](const PathResult& r) { return to_rows(r.path); });

  py::class_<Frontier>(m, "Frontier")
      .def_readonly("point", &Frontier::point)
      .def_readonly("centroid", &Frontier::centroid)
      .def_readonly("cost", &Frontier::cost)
      .def_readonly("cells", &Frontier::cells);

  m.def("plan_path",
        [](const Grid& g, const Eigen::Vector2d& s, const Eigen::Vector2d& e, const GridPlannerConfig& c, double tol) {
          const GridView v = g.view();
          py::gil_scoped_release nogil;
          return plan_path(v, s, e, c, tol);
        },
        py::arg("grid"), py::arg("start"), py::arg("goal"), py::arg("config") = GridPlannerConfig(), py::arg("goal_tolerance") = 1.0);
  m.def("cost_to_go",
        [](const Grid& g, const Rows& sources, const Eigen::VectorXf& cost, const GridPlannerConfig& c) {
          if (sources.rows() != cost.size()) throw std::invalid_argument("one cost per source is required");
          const GridView v = g.view();
          std::vector<std::pair<V2, float>> s;
          for (Eigen::Index i = 0; i < sources.rows(); ++i) s.emplace_back(V2(sources(i, 0), sources(i, 1)), cost[i]);
          std::vector<float> out;
          {
            py::gil_scoped_release nogil;
            cost_to_go(v, s, c, out);
          }
          py::array_t<float> a({py::ssize_t(v.h), py::ssize_t(v.w)});
          std::memcpy(a.mutable_data(), out.data(), out.size() * sizeof(float));
          return a;
        },
        py::arg("grid"), py::arg("sources"), py::arg("source_cost"), py::arg("config") = GridPlannerConfig());
  m.def("find_frontiers",
        [](const Grid& g, const Eigen::Vector2d& s, const GridPlannerConfig& c, int min_cells) {
          const GridView v = g.view();
          py::gil_scoped_release nogil;
          return find_frontiers(v, s, c, min_cells);
        },
        py::arg("grid"), py::arg("start"), py::arg("config") = GridPlannerConfig(), py::arg("min_cells") = 6);

  py::class_<Disc>(m, "Disc")
      .def(py::init([](double x, double y, double r) { return Disc{x, y, r}; }), py::arg("x"), py::arg("y"), py::arg("r"))
      .def_readwrite("x", &Disc::x)
      .def_readwrite("y", &Disc::y)
      .def_readwrite("r", &Disc::r);
  py::class_<MovingDisc>(m, "MovingDisc")
      .def(py::init([](const Eigen::Vector2d& p, const Eigen::Vector2d& v, double r, double s) { return MovingDisc{p, v, r, s}; }),
           py::arg("position"), py::arg("velocity"), py::arg("radius"), py::arg("sigma_v") = 0.2);

  py::class_<LocalPlannerConfig>(m, "LocalPlannerConfig")
      .def(py::init<>())
      .def_readwrite("footprint", &LocalPlannerConfig::footprint)
      .def_readwrite("margin_speed", &LocalPlannerConfig::margin_speed)
      .def_readwrite("person_sigma_v", &LocalPlannerConfig::person_sigma_v)
      .def_readwrite("person_gap", &LocalPlannerConfig::person_gap)
      .def_readwrite("min_speed", &LocalPlannerConfig::min_speed)
      .def_readwrite("own_radius", &LocalPlannerConfig::own_radius)
      .def_readwrite("margin", &LocalPlannerConfig::margin)
      .def_readwrite("comfortable", &LocalPlannerConfig::comfortable)
      .def_readwrite("max_vx", &LocalPlannerConfig::max_vx)
      .def_readwrite("min_vx", &LocalPlannerConfig::min_vx)
      .def_readwrite("max_vy", &LocalPlannerConfig::max_vy)
      .def_readwrite("max_wz", &LocalPlannerConfig::max_wz)
      .def_readwrite("acc_x", &LocalPlannerConfig::acc_x)
      .def_readwrite("acc_y", &LocalPlannerConfig::acc_y)
      .def_readwrite("acc_w", &LocalPlannerConfig::acc_w)
      .def_readwrite("lag_v", &LocalPlannerConfig::lag_v)
      .def_readwrite("lag_w", &LocalPlannerConfig::lag_w)
      .def_readwrite("creep", &LocalPlannerConfig::creep)
      .def_readwrite("decel", &LocalPlannerConfig::decel)
      .def_readwrite("stop_reaction", &LocalPlannerConfig::stop_reaction)
      .def_readwrite("horizon", &LocalPlannerConfig::horizon)
      .def_readwrite("dynamic_horizon", &LocalPlannerConfig::dynamic_horizon)
      .def_readwrite("dt", &LocalPlannerConfig::dt)
      .def_readwrite("samples_vx", &LocalPlannerConfig::samples_vx)
      .def_readwrite("samples_vy", &LocalPlannerConfig::samples_vy)
      .def_readwrite("samples_wz", &LocalPlannerConfig::samples_wz)
      .def_readwrite("w_goal", &LocalPlannerConfig::w_goal)
      .def_readwrite("w_heading", &LocalPlannerConfig::w_heading)
      .def_readwrite("w_clearance", &LocalPlannerConfig::w_clearance)
      .def_readwrite("w_smooth", &LocalPlannerConfig::w_smooth)
      .def_readwrite("w_lateral", &LocalPlannerConfig::w_lateral)
      .def_readwrite("w_backward", &LocalPlannerConfig::w_backward)
      .def_readwrite("w_reference", &LocalPlannerConfig::w_reference)
      .def_readwrite("w_dynamic", &LocalPlannerConfig::w_dynamic)
      .def_readwrite("w_dynamic_hit", &LocalPlannerConfig::w_dynamic_hit)
      .def_readwrite("explain", &LocalPlannerConfig::explain)
      .def_readwrite("avoid", &LocalPlannerConfig::avoid)
      .def_readwrite("commit", &LocalPlannerConfig::commit)
      .def_readwrite("w_avoid", &LocalPlannerConfig::w_avoid)
      .def_readwrite("joint", &LocalPlannerConfig::joint)
      .def_readwrite("turn_case", &LocalPlannerConfig::turn_case)
      .def_readwrite("stop_case", &LocalPlannerConfig::stop_case)
      .def_readwrite("reactions_limited", &LocalPlannerConfig::reactions_limited)
      .def_readwrite("side_response", &LocalPlannerConfig::side_response)
      .def_readwrite("back_response", &LocalPlannerConfig::back_response)
      .def_readwrite("slew", &LocalPlannerConfig::slew)
      .def_readwrite("soft_limit", &LocalPlannerConfig::soft_limit)
      .def_readwrite("soft_radius", &LocalPlannerConfig::soft_radius)
      .def_readwrite("w_limit", &LocalPlannerConfig::w_limit)
      .def_readwrite("hard_limit", &LocalPlannerConfig::hard_limit)
      .def_readwrite("prune", &LocalPlannerConfig::prune)
      .def_readwrite("own_first", &LocalPlannerConfig::own_first)
      .def_readwrite("w_severity", &LocalPlannerConfig::w_severity);

  py::class_<LocalResult>(m, "LocalResult")
      .def_readonly("feasible", &LocalResult::feasible)
      .def_readonly("command", &LocalResult::command)
      .def_readonly("score", &LocalResult::score)
      .def_readonly("clearance", &LocalResult::clearance)
      .def_readonly("time_to_collision", &LocalResult::time_to_collision)
      .def_readonly("time_to_contact", &LocalResult::time_to_contact)
      .def_readonly("candidates", &LocalResult::candidates)
      .def_readonly("admissible", &LocalResult::admissible)
      .def_readonly("ms", &LocalResult::ms)
      .def_readonly("unavoidable", &LocalResult::unavoidable)
      .def_readonly("evaluated", &LocalResult::evaluated)
      .def_readonly("rollouts", &LocalResult::rollouts)
      .def_property_readonly("table", [](const LocalResult& r) {
        CArray<float> t({py::ssize_t(r.table.size()), py::ssize_t(12)});
        for (size_t i = 0; i < r.table.size(); ++i) std::copy(r.table[i].begin(), r.table[i].end(), t.mutable_data(py::ssize_t(i), 0));
        return t;
      })
      .def_property_readonly("trajectory", [](const LocalResult& r) {
        Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor> t(Eigen::Index(r.trajectory.size()), 3);
        for (size_t i = 0; i < r.trajectory.size(); ++i) t.row(Eigen::Index(i)) = r.trajectory[i].transpose();
        return t;
      });

  m.def("plan_local",
        [](const Grid& g, const V3& pose, const V3& velocity, std::optional<CArray<float>> ctg, const std::vector<MovingDisc>& moving,
           std::optional<Rows> reference, double speed_limit, double goal_distance, double goal_yaw, const LocalPlannerConfig& c, double age, double soft_speed) {
          const GridView v = g.view();
          LocalRequest q;
          q.soft_speed = soft_speed;
          q.pose = pose, q.velocity = velocity, q.speed_limit = speed_limit, q.age = age;
          if (ctg) {
            if (ctg->ndim() != 2 || ctg->shape(0) != v.h || ctg->shape(1) != v.w)
              throw std::invalid_argument("cost_to_go must have the shape of the grid");
            q.cost_to_go = ctg->data();
          }
          q.moving = moving;
          if (reference) q.reference = from_rows(*reference);
          q.goal_distance = goal_distance, q.goal_yaw = goal_yaw;
          py::gil_scoped_release nogil;
          return plan_local(v, q, c);
        },
        py::arg("grid"), py::arg("pose"), py::arg("velocity"), py::arg("cost_to_go") = py::none(),
        py::arg("moving") = std::vector<MovingDisc>{}, py::arg("reference") = py::none(), py::arg("speed_limit") = 1e9,
        py::arg("goal_distance") = 1e9, py::arg("goal_yaw") = std::numeric_limits<double>::quiet_NaN(),
        py::arg("config") = LocalPlannerConfig(), py::arg("age") = 0.0, py::arg("soft_speed") = 1e9);
}

}  // namespace g1rt

PYBIND11_MODULE(_plan2, m) { g1rt::bind_planner(m); }
