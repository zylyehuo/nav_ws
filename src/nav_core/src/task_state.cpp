// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "nav_core/task_manager.hpp"

#include <algorithm>
#include <cmath>
#include <set>

double TaskManager::seconds() const {
  return now().seconds();
}

bool TaskManager::fresh() const {
  const double age = seconds() - last_odom_stamp_;
  return odom_ && age >= 0 && age < .5;
}

bool TaskManager::running() const {
  static const std::set<std::string> states = {"PLANNING", "ACTIVE", "REPLANNING", "BLOCKED",
                                               "EMERGENCY_STOP"};
  return !emergency_stop_ && states.count(state_);
}

std::string TaskManager::visibleState() const {
  return paused_ && !emergency_stop_ ? "PAUSED" : state_;
}

void TaskManager::publishState() {
  String msg;
  msg.data = visibleState();
  if (msg.data != published_state_) {
    published_state_ = msg.data;
    state_pub_->publish(msg);
  }
}

void TaskManager::state(const std::string &value) {
  state_ = value;
  publishState();
}

void TaskManager::pause(bool enabled) {
  if (paused_ == enabled)
    return;
  paused_ = enabled;
  settle_position_.reset();
  brake();
  publishState();
}

void TaskManager::brake() {
  command_ = Twist();
  last_command_stamp_ = -1e9;
  cmd_pub_->publish(Twist());
}

void TaskManager::halt() {
  trajectory_finished_ = false;
  settle_position_.reset();
  brake();
  pending_global_plan_.reset();
  hold_ = false;
  Stop m;
  m.task_id = task_id_;
  m.data = true;
  stop_pub_->publish(m);
}

bool TaskManager::finite(const geometry_msgs::msg::Point &p) {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

double TaskManager::distance(const geometry_msgs::msg::Point &a,
                             const geometry_msgs::msg::Point &b) {
  return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
}

// Use distinct localization samples so odometry and TF pose sources have
// the same arrival criterion, including when twist is unavailable.
void TaskManager::checkArrival() {
  if (paused_ || !running() || !fresh() || !goal_) {
    settle_position_.reset();
    return;
  }
  auto position = odom_->pose.pose.position;
  auto target = goal_->pose.position;
  if (goal_dimensions_ == 2)
    target.z = position.z = 0.;
  const double error = distance(position, target);
  const bool inside = error < goal_tolerance_;
  if (!inside && !trajectory_finished_) {
    settle_position_.reset();
    return;
  }
  if (!settle_position_ || inside != settle_inside_ || last_odom_stamp_ < settle_stamp_ ||
      distance(position, *settle_position_) > std::min(0.005, goal_tolerance_ * 0.1)) {
    settle_position_ = position;
    settle_stamp_ = last_odom_stamp_;
    settle_inside_ = inside;
    return;
  }
  if (last_odom_stamp_ - settle_stamp_ < 0.5)
    return;
  halt();
  // Retry an unfinished approach to the requested goal once. A deliberately
  // partial global route cannot certify completion of the original task.
  if (!inside && !retried_arrival_ && plan_ && !plan_->path.poses.empty() &&
      distance(plan_->path.poses.back().pose.position, goal_->pose.position) < goal_tolerance_) {
    Pose request = *goal_;
    request.header.stamp = now();
    RCLCPP_INFO(get_logger(),
                "Settled %.3f m from goal after trajectory completion; retrying the original goal",
                error);
    goal(request, true);
    return;
  }
  state(inside ? "SUCCEEDED" : "FAILED");
  RCLCPP_INFO(get_logger(),
              "Settled goal check: %s, odometry stamp %.9f, position=(%.3f, %.3f, %.3f), "
              "error=%.3f m, tolerance=%.3f m",
              state_.c_str(), last_odom_stamp_, position.x, position.y, odom_->pose.pose.position.z,
              error, goal_tolerance_);
}

void TaskManager::tick() {
  if (emergency_stop_) {
    brake();
    return;
  }
  const double t = seconds();
  if (buffer_) {
    try {
      const auto transform =
          buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
      const double stamp = rclcpp::Time(transform.header.stamp).seconds();
      if (t - stamp >= 0 && t - stamp < .5) {
        Odom o;
        o.header = transform.header;
        o.child_frame_id = base_frame_;
        const auto &p = transform.transform.translation;
        o.pose.pose.position.x = p.x;
        o.pose.pose.position.y = p.y;
        o.pose.pose.position.z = p.z;
        o.pose.pose.orientation = transform.transform.rotation;
        odom_ = o;
        last_odom_stamp_ = stamp;
      }
    } catch (const tf2::TransformException &) {
    }
  }
  const bool valid_odom = fresh();
  const bool clock_pending = odom_ && t < last_odom_stamp_;
  if (!valid_odom && !clock_pending && (state_ == "WAITING" || running())) {
    RCLCPP_WARN(get_logger(),
                "Localization freshness check failed: age=%.6fs, now=%.6f, "
                "stamp=%.6f; cancelling active task",
                t - last_odom_stamp_, t, last_odom_stamp_);
    halt();
    goal_.reset();
    plan_.reset();
    state("WAITING_LOCALIZATION");
    showGoal();
    clearDisplay();
  } else if (valid_odom && state_ == "WAITING_LOCALIZATION")
    state("WAITING");
  if (valid_odom && running() && pending_global_plan_) {
    auto pending = std::move(*pending_global_plan_);
    pending_global_plan_.reset();
    if (pending.task_id == task_id_)
      acceptPlan(pending);
  }
  if (state_ == "WAITING_LOCALIZATION")
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Waiting for localization input; simulation ground "
                         "truth is not used.");
  checkArrival();
  const bool allowed = state_ == "ACTIVE" || state_ == "REPLANNING" ||
                       (hold_ && (state_ == "PLANNING" || state_ == "EMERGENCY_STOP"));
  const double command_age = t - last_command_stamp_;
  const bool command_is_fresh = command_age >= 0 && command_age < 0.3;
  const bool can_move = !paused_ && allowed && valid_odom && command_is_fresh;
  cmd_pub_->publish(can_move ? command_ : Twist());
}
