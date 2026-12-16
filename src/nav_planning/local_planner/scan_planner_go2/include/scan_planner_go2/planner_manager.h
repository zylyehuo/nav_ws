#ifndef _PLANNER_MANAGER_H_
#define _PLANNER_MANAGER_H_

#include <stdlib.h>

#include <bspline_opt/bspline_optimizer.h>
#include <nav_trajectory/uniform_bspline.h>
#include <scan_planner_go2/environment/grid_map.h>
#include <scan_planner_go2/plan_container.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_go2/planning_visualization.h>

namespace scan_planner {

// Fast Planner Manager
// Key algorithms of mapping and planning are called

class SCANPlannerManager {
  // SECTION stable
public:
  SCANPlannerManager();
  ~SCANPlannerManager();

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /* main planning interface */
  bool reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel, Eigen::Vector3d start_acc,
                     Eigen::Vector3d end_pt, Eigen::Vector3d end_vel, bool flag_polyInit,
                     bool flag_randomPolyTraj, double start_yaw);
  bool EmergencyStop(Eigen::Vector3d stop_pos);
  void initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis = nullptr);
  void recordTerminalMap() const;
  void setReplanDeadline(std::chrono::steady_clock::time_point deadline) {
    bspline_optimizer_rebound_->a_star_->setDeadline(deadline);
  }

  PlanParameters pp_;
  LocalTrajData local_data_;
  GridMap::Ptr grid_map_;

private:
  rclcpp::Node *node_{nullptr};
  /* main planning algorithms & modules */
  PlanningVisualization::Ptr visualization_;

  BsplineOptimizer::Ptr bspline_optimizer_rebound_;

  int continuous_failures_count_{0};
  bool terrain_reference_{false};
  bool debug_direct_segment_{false};
  std::string debug_spline_stages_file_;
  int diagnostic_attempt_{0};
  bool diagnostic_snapshot_saved_{false};
  int diagnostic_next_failure_snapshot_{20};
  void recordDetourSnapshot(nav_trajectory::UniformBspline &pos, double interval,
                                 const Eigen::Vector3d &start, const Eigen::Vector3d &target,
                                 double yaw, const std::vector<Eigen::Vector3d> &derivatives,
                                 bool force = false);
  void recordSplineStage(const char *stage, const Eigen::MatrixXd &points, double interval);
  double body_height_{0.3}, max_step_height_{0.2};
  double footprint_radius_{0.25}, footprint_offset_{0.18}, inflation_up_{0.1};

  void updateTrajInfo(const nav_trajectory::UniformBspline &position_traj,
                      const rclcpp::Time time_now);
  bool checkDynamicFeasibility(nav_trajectory::UniformBspline position_traj);

  void reparamBspline(nav_trajectory::UniformBspline &bspline,
                      vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                      Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc);

  bool refineTrajAlgo(nav_trajectory::UniformBspline &traj,
                      vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts,
                      Eigen::MatrixXd &optimal_control_points);

  // !SECTION stable

  // SECTION developing

public:
  typedef unique_ptr<SCANPlannerManager> Ptr;

  // !SECTION
};
} // namespace scan_planner

#endif
