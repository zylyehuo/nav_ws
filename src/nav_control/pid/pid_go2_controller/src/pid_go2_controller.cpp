#include "pid_go2_controller/closed_loop_controller.hpp"

#include <cmath>
#include <stdexcept>
#include <rclcpp/create_timer.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace pid_go2_controller {

ClosedLoopController::ClosedLoopController() : Node("pid_go2_controller") {
  time_forward_ = declare_parameter<double>("time_forward", 0.8);
  heading_preview_distance_ = declare_parameter<double>("heading_preview_distance", 0.0);
  if (!std::isfinite(heading_preview_distance_) || heading_preview_distance_ < 0.0)
    throw std::invalid_argument("heading_preview_distance must be finite and nonnegative");
  timed_path_tracking_distance_ = declare_parameter<double>("timed_path_tracking_distance", 0.0);
  if (!std::isfinite(timed_path_tracking_distance_) || timed_path_tracking_distance_ < 0.0)
    throw std::invalid_argument("timed_path_tracking_distance must be finite and nonnegative");
  spline_tracking_distance_ = declare_parameter<double>("spline_tracking_distance", 0.0);
  if (!std::isfinite(spline_tracking_distance_) || spline_tracking_distance_ < 0.0)
    throw std::invalid_argument("spline_tracking_distance must be finite and nonnegative");
  heading_error_threshold_ = declare_parameter<double>("heading_error_threshold", 0.8);
  kp_pos_ = declare_parameter<double>("kp_pos", 0.8);
  kp_pos_path_ = declare_parameter<double>("kp_pos_path", 0.8);
  kp_yaw_ = declare_parameter<double>("kp_yaw", 1.5);
  max_vx_ = declare_parameter<double>("max_vx", 1.5);
  max_acceleration_ = declare_parameter<double>("max_acceleration", 1.0);
  max_vy_ = declare_parameter<double>("max_vy", 0.35);
  max_vyaw_ = declare_parameter<double>("max_vyaw", 1.0);
  finish_dist_ = declare_parameter<double>("finish_dist", 0.15);

  plan_sub_ = create_subscription<nav_interfaces::msg::NavPlan>(
      "opt_plan", 10, std::bind(&ClosedLoopController::planCallback, this, std::placeholders::_1));
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "body_pose", rclcpp::SensorDataQoS(),
      std::bind(&ClosedLoopController::odomCallback, this, std::placeholders::_1));
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
  reference_pub_ =
      create_publisher<nav_msgs::msg::Odometry>("controller/reference", rclcpp::SensorDataQoS());
  completed_pub_ =
      create_publisher<nav_interfaces::msg::NavPlanStatus>("controller/plan_completed", 10);
  execution_frozen_pub_ = create_publisher<std_msgs::msg::Bool>("controller/execution_frozen", 10);
  cmd_timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.01),
                                    std::bind(&ClosedLoopController::cmdCallback, this));
  stop_sub_ = create_subscription<nav_interfaces::msg::NavStop>(
      "nav/stop", 10, [this](const nav_interfaces::msg::NavStop::SharedPtr msg) {
        if (msg->data && task_.cancel(msg->task_id)) {
          pending_plan_.reset();
          receive_traj_ = false;
          publishStop();
        }
      });
  state_sub_ = create_subscription<std_msgs::msg::String>(
      "nav/state", rclcpp::QoS(1).transient_local(),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        nav_state_ = msg->data;
        const bool blocked = msg->data != "ACTIVE" && msg->data != "REPLANNING";
        // ACTIVE <-> REPLANNING does not pause trajectory execution.
        // Reset only when permission changes, not on planner state updates.
        if (blocked != execution_blocked_)
          last_update_time_ = now();
        execution_blocked_ = blocked;
      });
  last_update_time_ = now();
  RCLCPP_INFO(get_logger(), "Closed-loop controller ready");
}

void ClosedLoopController::odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  odom_frame_ = msg->header.frame_id;
  odom_stamp_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
  odom_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
  odom_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
  const auto &q = msg->pose.pose.orientation;
  const auto &v = msg->twist.twist.linear;
  // nav_msgs/Odometry twist is expressed in child_frame_id.
  odom_velocity_world_ = Eigen::Quaterniond(q.w, q.x, q.y, q.z) * Eigen::Vector3d(v.x, v.y, v.z);
  have_odom_ = true;
  if (pending_plan_) {
    auto pending = pending_plan_;
    pending_plan_.reset();
    planCallback(pending);
  }
}

} // namespace pid_go2_controller

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pid_go2_controller::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
