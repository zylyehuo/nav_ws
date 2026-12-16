#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#ifndef _SCAN_REPLAN_FSM_H_
#define _SCAN_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <scan_planner_go2/environment/grid_map.h>
#include <scan_planner_go2/msg/data_disp.hpp>
#include <scan_planner_go2/planner_manager.h>
#include <scan_planner_go2/reference_trajectory.h>
#include <std_msgs/msg/string.hpp>
#include <scan_planner_go2/planning_visualization.h>

using std::vector;

namespace scan_planner {

class SCANReplanFSM {

private:
  /* ---------- flag ---------- */
  enum FSM_EXEC_STATE { INIT, WAIT_TARGET, GEN_NEW_TRAJ, REPLAN_TRAJ, EXEC_TRAJ, EMERGENCY_STOP };
  enum NAVI_MODE {
    MANUAL_TARGET = 1,
    PRESET_TARGET = 2,
    REFERENCE_PATH = 3,
  };

  /* planning utils */
  SCANPlannerManager::Ptr planner_manager_;
  std::unique_ptr<ReferenceTrajectory> reference_;
  nav_interfaces::TaskGate task_;
  rclcpp::Publisher<nav_interfaces::msg::NavStatus>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr stop_sub_;
  PlanningVisualization::Ptr visualization_;
  scan_planner_go2::msg::DataDisp data_disp_;

  /* parameters */
  int navi_mode_; // 1 manual select, 2 hard code
  double no_replan_thresh_, replan_thresh_;
  std::vector<Eigen::Vector3d> preset_waypoints_;
  int waypoint_num_;
  double planning_horizon_;
  double reference_path_min_dist_{0.2};
  double emergency_time_;
  double self_inflation_z_up_, self_inflation_z_down_;
  double self_double_cylinder_radius_, self_double_cylinder_offset_;
  double body_height_;
  std::string self_inflation_frame_id_;

  /* planning data */
  bool trigger_, have_target_, have_odom_, have_new_target_;
  bool preset_started_{false};
  bool rviz_odom_ready_;
  bool go2_execution_frozen_;
  bool enable_fail_safe_, need_hover_stop_;
  FSM_EXEC_STATE exec_state_;
  int continuously_called_times_{0};
  int replan_fail_count_{0};
  int max_replan_fail_count_{1000};
  double generation_retry_seconds_{0.0};
  rclcpp::Time generation_start_;
  std::chrono::steady_clock::time_point replan_deadline_{std::chrono::steady_clock::time_point::max()};
  double longest_failed_attempt_{0.0};
  rclcpp::Time last_freeze_update_time_;

  Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
  Eigen::Quaterniond odom_orient_;
  int64_t odom_stamp_ns_{0};

  Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
  Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
  Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
  std::vector<Eigen::Vector3d> active_waypoints_;
  int current_wp_;

  bool flag_escape_emergency_;

  /* ROS utils */
  rclcpp::Node *node_{nullptr};
  rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_interfaces::msg::NavPlan>::SharedPtr plan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go2_execution_frozen_sub_;
  void publishLocalPlan(bool hold_position = false);
  rclcpp::Publisher<nav_interfaces::msg::NavPlan>::SharedPtr local_plan_pub_;
  rclcpp::Publisher<scan_planner_go2::msg::DataDisp>::SharedPtr data_disp_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr self_inflation_pub_;

  /* helper functions */
  bool callReboundReplan(bool flag_use_poly_init,
                         bool flag_randomPolyTraj); // front-end and back-end method
  bool callEmergencyStop(Eigen::Vector3d stop_pos); // front-end and back-end method
  bool planFromCurrentTraj();
  void setStartStateFromOdomOrCurrentTraj();

  /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
  void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
  void printFSMExecState();

  void planGlobalTrajbyGivenWps();
  bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
  bool planNextWaypoint();
  bool isWaypointSequenceMode() const;
  void getLocalTarget();
  void finishProcess();
  void publishSelfInflationMarker();
  double getOdomYaw() const;
  double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
  void updateLocalTrajTimeFreeze();

  /* ROS functions */
  void execFSMCallback();
  void checkCollisionCallback();
  void rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
  void waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
  void refreshLatestOdometry();
  void go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);

  bool checkCollision();

public:
  SCANReplanFSM(/* args */) {}
  ~SCANReplanFSM() {}

  void init(rclcpp::Node *node);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

} // namespace scan_planner

#endif
