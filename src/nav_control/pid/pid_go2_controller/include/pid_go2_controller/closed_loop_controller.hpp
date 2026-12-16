#pragma once

#include <cstdint>
#include <memory>
#include <vector>
#include <string>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_trajectory/uniform_bspline.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>

namespace pid_go2_controller {

class ClosedLoopController : public rclcpp::Node {
public:
  ClosedLoopController();

private:
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg);

  void planCallback(const nav_interfaces::msg::NavPlan::ConstSharedPtr msg);
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg);

  static double normalizeAngle(double angle);
  void preparePathSpeeds();
  double projectedPathProgress(bool initialize = false) const;
  size_t pathSegment(double t) const;
  Eigen::Vector3d desiredPosition(double t) const;
  Eigen::Vector3d desiredVelocity(double t) const;
  double desiredYawRate(double t) const;
  double estimateDesiredYaw(double t_cur, const Eigen::Vector3d &pos_des) const;

  static Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm);
  void publishStop(double yaw_rate = 0.0);
  void publishExecutionFrozen(bool frozen);
  void publishReference(const rclcpp::Time &stamp, const Eigen::Vector3d &pos_des,
                        const Eigen::Vector3d &vel_des);
  geometry_msgs::msg::Twist trackingCommand(const Eigen::Vector2d &pos_error,
                                            Eigen::Vector3d vel_des, double yaw_error,
                                            double progress_rate, double dt, double body_yaw);
  void cmdCallback();

  rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr stop_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr reference_pub_;
  rclcpp::Publisher<nav_interfaces::msg::NavPlanStatus>::SharedPtr completed_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::Subscription<nav_interfaces::msg::NavPlan>::SharedPtr plan_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;

  std::string odom_frame_;
  bool have_odom_{false};
  int64_t odom_stamp_ns_{0};
  Eigen::Vector3d odom_velocity_world_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double last_command_yaw_rate_{0.0};

  std::vector<Eigen::Vector3d> path_points_;
  std::vector<double> path_times_;
  std::vector<double> path_speeds_;
  std::vector<double> path_segment_limits_;
  std::vector<nav_trajectory::UniformBspline> spline_;
  bool spline_input_{false};
  bool catching_up_{false};
  bool geometric_path_{false};
  bool use_path_orientation_{false};
  std::vector<double> path_yaws_;

  nav_interfaces::TaskGate task_;
  nav_interfaces::msg::NavPlan::ConstSharedPtr pending_plan_;
  std_msgs::msg::Header active_header_;
  bool completion_sent_{false};
  bool receive_traj_{false};
  bool execution_blocked_{false};
  bool hold_position_{false};
  std::string nav_state_;
  double traj_duration_{0.0};
  double exec_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time scheduled_start_time_{0, 0, RCL_ROS_TIME};
  Eigen::Vector2d last_command_world_{Eigen::Vector2d::Zero()};

  double time_forward_;
  double heading_preview_distance_;
  double heading_error_threshold_;
  double kp_pos_;
  double kp_pos_path_;
  double kp_yaw_;
  double max_vx_;
  double max_vy_;
  double max_vyaw_;
  double finish_dist_;
  double max_acceleration_;
  double timed_path_tracking_distance_;
  double spline_tracking_distance_;
};

} // namespace pid_go2_controller
