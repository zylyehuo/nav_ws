#pragma once
#include <scan_planner_go2/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
namespace scan_planner {
// Reference interpolation for lookahead; not an obstacle-aware global planner.
class ReferenceTrajectory {
public:
  ReferenceTrajectory(rclcpp::Node *node, double speed) : node_(node), max_vel_(speed) {}
  // Goal-only guidance is geometric; local replanning owns velocity/acceleration.
  bool planGlobalTraj(const Eigen::Vector3d &start, const Eigen::Vector3d &goal);
  bool planGlobalTrajWaypoints(const Eigen::Vector3d &, const Eigen::Vector3d &,
                               const Eigen::Vector3d &, const std::vector<Eigen::Vector3d> &,
                               const Eigen::Vector3d &, const Eigen::Vector3d &);
  GlobalTrajData global_data_;

private:
  rclcpp::Node *node_;
  double max_vel_;
};
}
