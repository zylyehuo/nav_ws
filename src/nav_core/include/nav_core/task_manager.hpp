// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_interfaces/msg/nav_goal.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

class TaskManager final : public rclcpp::Node {
public:
  TaskManager();
  void halt();

private:
  using Plan = nav_interfaces::msg::NavPlan;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::Twist;
  using Odom = nav_msgs::msg::Odometry;
  using Path = nav_msgs::msg::Path;
  using Marker = visualization_msgs::msg::Marker;
  using String = std_msgs::msg::String;
  using Goal = nav_interfaces::msg::NavGoal;
  using Stop = nav_interfaces::msg::NavStop;
  using Status = nav_interfaces::msg::NavStatus;

  void configureParameters();
  void subscribeTaskInputs();
  void createTaskServices();

  double seconds() const;
  bool fresh() const;
  bool running() const;
  std::string visibleState() const;
  void publishState();
  void state(const std::string &value);
  void pause(bool enabled);
  void brake();
  static bool finite(const geometry_msgs::msg::Point &p);
  static double distance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);
  void checkArrival();
  void tick();

  void goal(const Pose &msg, bool retry = false);
  void createPlanPublishers();
  bool acceptPlan(const Plan &msg);
  void subscribePlanUpdates();
  void plannerStatus(const Status &msg);

  void configureVisualization();
  void showGoal();
  void showPoints(const Path &path);
  void clearDisplay();

  template <class Message, class Callback>
  void subscribe(const std::string &topic, Callback callback,
                 const rclcpp::QoS &qos = rclcpp::QoS(10)) {
    subscriptions_.push_back(create_subscription<Message>(
        topic, qos, [callback](typename Message::ConstSharedPtr m) { callback(*m); }));
  }

  // Opaque identity, not sensor/trajectory time; remains increasing across node restarts.
  uint64_t task_id_ =
      static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
  bool emergency_stop_ = false;
  bool paused_ = false;
  bool hold_ = false;
  std::string state_ = "WAITING";
  std::string published_state_;

  bool use_global_planner_;
  bool use_local_planner_;
  bool use_optimizer_;
  std::string global_frame_;
  std::string base_frame_;
  std::string pose_source_;
  double goal_tolerance_;
  double last_odom_stamp_ = -1e9;
  double last_command_stamp_ = -1e9;
  int goal_dimensions_;

  std::optional<Pose> goal_;
  std::optional<Plan> plan_;
  std::optional<Plan> pending_global_plan_;
  std::optional<std_msgs::msg::Header> execution_header_;
  std::optional<Odom> odom_;
  bool trajectory_finished_ = false;
  bool settle_inside_ = false;
  bool retried_arrival_ = false;
  std::optional<geometry_msgs::msg::Point> settle_position_;
  double settle_stamp_ = 0.;
  Twist command_;

  rclcpp::Publisher<String>::SharedPtr state_pub_;
  rclcpp::Publisher<Stop>::SharedPtr stop_pub_;
  rclcpp::Publisher<Goal>::SharedPtr global_goal_pub_;
  rclcpp::Publisher<Plan>::SharedPtr global_plan_pub_;
  rclcpp::Publisher<Plan>::SharedPtr local_plan_pub_;
  rclcpp::Publisher<Plan>::SharedPtr opt_plan_pub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<Marker>::SharedPtr goal_vis_pub_, points_pub_;
  std::map<std::string, rclcpp::Publisher<Path>::SharedPtr> vis_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};
