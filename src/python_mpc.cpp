#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include "local_planner/cloud_path_mpc.hpp"

namespace py = pybind11;
using namespace local_planner;
using CloudMatrix = Eigen::Matrix<double, Eigen::Dynamic, 2, Eigen::RowMajor>;

// Owned by the local planner's single solver worker. No ROS graph endpoints.
class EmbeddedSolver {
 public:
  EmbeddedSolver(double clearance, double margin, double weight, int steps, double position, double yaw)
      : pose_(.04, clearance, ObstacleCost{margin, weight}, steps, {position,yaw}) {}

  CloudPoseMpcResult solve(uint64_t epoch, const Point& goal, const Point& previous,
                           bool plan_yaw, double goal_yaw, double previous_yaw,
                           Eigen::Ref<const CloudMatrix> cloud, bool route) {
    auto start = std::chrono::steady_clock::now();
    if (cloud.rows() > 500000) throw std::invalid_argument("oversized MPC obstacle cloud");
    Points points;
    points.reserve(cloud.rows());
    for (Eigen::Index i = 0; i < cloud.rows(); ++i) points.emplace_back(cloud(i, 0), cloud(i, 1));
    if (epoch != epoch_) {
      planar_.reset();
      epoch_ = epoch;
    }
    if (plan_yaw) return pose_.solve(goal, goal_yaw, points, previous, previous_yaw, start, route);
    auto xy = planar_.solve(goal, points, previous);
    CloudPoseMpcResult result;
    result.success = xy.success;
    result.blocked = xy.blocked;
    result.error = xy.error;
    result.velocity = xy.velocity;
    result.solve_ms = xy.solve_ms;
    for (const auto& p : xy.path) result.poses.emplace_back(p.x(), p.y(), 0.);
    return result;
  }
 private:
  CloudPoseMpc pose_;
  PlanarMpc planar_;
  uint64_t epoch_ = 0;
};

PYBIND11_MODULE(_astribot_mpc, m) {
  py::class_<CloudPoseMpcResult>(m, "Solution")
      .def_readonly("success", &CloudPoseMpcResult::success)
      .def_readonly("blocked", &CloudPoseMpcResult::blocked)
      .def_readonly("error", &CloudPoseMpcResult::error)
      .def_readonly("solve_ms", &CloudPoseMpcResult::solve_ms)
      .def_readonly("velocity", &CloudPoseMpcResult::velocity)
      .def_readonly("yaw_rate", &CloudPoseMpcResult::yaw_rate)
      .def_readonly("poses", &CloudPoseMpcResult::poses);
  py::class_<EmbeddedSolver>(m, "Solver")
      .def(py::init<double, double, double, int, double, double>(),
           py::arg("clearance"), py::arg("margin"), py::arg("weight"), py::arg("steps"),
           py::arg("position_tolerance")=GoalTolerance{}.position, py::arg("yaw_tolerance")=GoalTolerance{}.yaw)
      .def("solve", &EmbeddedSolver::solve, py::call_guard<py::gil_scoped_release>());
}
