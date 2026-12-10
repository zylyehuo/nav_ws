// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "nav_core/task_manager.hpp"

#include <cmath>
#include <stdexcept>
#include <rclcpp/create_timer.hpp>
#include <std_msgs/msg/bool.hpp>

TaskManager::TaskManager() : Node("task_manager") {
  configureParameters();
  createPlanPublishers();
  configureVisualization();
  subscribeTaskInputs();
  subscribePlanUpdates();
  createTaskServices();

  timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(.02),
                                [this] { tick(); });
  state("WAITING_LOCALIZATION");
}

void TaskManager::configureParameters() {
  use_global_planner_ = declare_parameter("use_global_planner", false);
  use_local_planner_ = declare_parameter("use_local_planner", true);
  use_optimizer_ = declare_parameter("use_plan_optimizer", true);
  base_frame_ = declare_parameter<std::string>("robot_base_frame", "base_link");
  pose_source_ = declare_parameter<std::string>("pose_source", "odom");
  if (pose_source_ != "odom" && pose_source_ != "tf")
    throw std::runtime_error("pose_source must be odom or tf");
  global_frame_ = declare_parameter<std::string>("frame_id", "map");
  goal_tolerance_ = declare_parameter("goal_tolerance", .2);
  goal_dimensions_ = declare_parameter("goal_dimensions", 3);
  if (goal_dimensions_ != 2 && goal_dimensions_ != 3)
    throw std::runtime_error("goal_dimensions must be 2 or 3");
  if (pose_source_ == "tf") {
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
  }
}

void TaskManager::subscribeTaskInputs() {
  cmd_pub_ = create_publisher<Twist>("cmd_vel", 10);
  subscribe<std_msgs::msg::Bool>("pause",
                                 [this](const std_msgs::msg::Bool &msg) { pause(msg.data); });
  subscribe<std_msgs::msg::Bool>("emergency_stop", [this](const std_msgs::msg::Bool &msg) {
    if (emergency_stop_ == msg.data)
      return;
    emergency_stop_ = msg.data;
    if (emergency_stop_) {
      halt();
      ++task_id_;
      goal_.reset();
      plan_.reset();
      state("EMERGENCY_STOP");
      showGoal();
      clearDisplay();
    } else {
      brake();
      state(fresh() ? "WAITING" : "WAITING_LOCALIZATION");
    }
  });
  for (const auto *topic : {"goal_pose", "move_base_simple/goal"})
    subscribe<Pose>(topic, [this](const Pose &m) { goal(m); });
  subscribe<Odom>(
      "odom",
      [this](const Odom &m) {
        if (pose_source_ == "odom" && m.header.frame_id == global_frame_) {
          odom_ = m;
          last_odom_stamp_ = rclcpp::Time(m.header.stamp).seconds();
        }
      },
      rclcpp::SensorDataQoS());
  subscribe<Twist>("controller/cmd_vel", [this](const Twist &m) {
    if (paused_ || emergency_stop_)
      return;
    if (std::isfinite(m.linear.x) && std::isfinite(m.linear.y) && std::isfinite(m.angular.z)) {
      command_ = m;
      last_command_stamp_ = seconds();
    }
  });
}

void TaskManager::createTaskServices() {
  pause_service_ = create_service<std_srvs::srv::SetBool>(
      "nav/pause", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                          std_srvs::srv::SetBool::Response::SharedPtr res) {
        pause(req->data);
        res->success = true;
        res->message = visibleState();
      });
  cancel_service_ = create_service<std_srvs::srv::Trigger>(
      "nav/cancel", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                           std_srvs::srv::Trigger::Response::SharedPtr res) {
        halt();
        goal_.reset();
        plan_.reset();
        if (!emergency_stop_)
          state("WAITING");
        showGoal();
        clearDisplay();
        res->success = true;
        res->message = "Cancelled";
      });
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskManager>();
  rclcpp::spin(node);
  if (rclcpp::ok())
    node->halt();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
