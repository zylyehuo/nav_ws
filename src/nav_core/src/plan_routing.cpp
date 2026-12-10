// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "nav_core/task_manager.hpp"

#include <nav_interfaces/msg/nav_plan_status.hpp>

void TaskManager::goal(const Pose &msg, bool retry) {
  if (emergency_stop_)
    return;
  if (!msg.header.frame_id.empty() && msg.header.frame_id != global_frame_) {
    RCLCPP_ERROR(get_logger(), "Goal must be in %s", global_frame_.c_str());
    return;
  }
  if (!finite(msg.pose.position))
    return;
  if (!odom_ || seconds() - last_odom_stamp_ > .5) {
    RCLCPP_WARN(get_logger(), "Goal ignored: no fresh odometry");
    return;
  }
  const bool replacing = state_ == "ACTIVE" || state_ == "REPLANNING";
  if (!replacing)
    brake();
  ++task_id_;
  pending_global_plan_.reset();
  goal_ = msg;
  execution_header_.reset();
  retried_arrival_ = retry;
  trajectory_finished_ = false;
  settle_position_.reset();
  Goal request;
  request.task_id = task_id_;
  request.header = msg.header;
  request.header.frame_id = global_frame_;
  request.pose = msg.pose;
  plan_.reset();
  clearDisplay();
  showGoal();
  state(replacing ? "REPLANNING" : "PLANNING");
  global_goal_pub_->publish(request);
}

void TaskManager::createPlanPublishers() {
  state_pub_ = create_publisher<String>("nav/state", rclcpp::QoS(1).transient_local());
  stop_pub_ = create_publisher<Stop>("nav/stop", 10);
  global_goal_pub_ = create_publisher<Goal>("nav/global_goal", 10);
  if (!use_global_planner_) {
    subscribe<Goal>("nav/global_goal", [this](const Goal &request) {
      if (!running() || request.task_id != task_id_)
        return;
      Plan direct;
      direct.task_id = request.task_id;
      direct.representation = Plan::PATH;
      direct.path.header = request.header;
      Pose destination;
      destination.pose = request.pose;
      destination.header = request.header;
      direct.path.poses.push_back(destination);
      global_plan_pub_->publish(direct);
    });
    global_plan_pub_ = create_publisher<Plan>("global_plan", 10);
  }
  if (!use_local_planner_)
    local_plan_pub_ = create_publisher<Plan>("local_plan", 10);
  if (!use_optimizer_)
    opt_plan_pub_ = create_publisher<Plan>("opt_plan", 10);
}

bool TaskManager::acceptPlan(const Plan &msg) {
  const auto count = msg.path.poses.size();
  bool valid = msg.path.header.frame_id == global_frame_;
  if (!use_global_planner_)
    valid = valid && msg.representation == Plan::PATH && count == 1;
  else if (use_local_planner_)
    valid = valid && count >= 2; // The local planner consumes sampled reference poses.
  else if (msg.representation == Plan::BSPLINE)
    valid = valid && !msg.control_points.empty(); // Display samples are optional.
  else
    valid = valid && msg.representation == Plan::PATH && count > 0;
  for (const auto &p : msg.path.poses)
    valid = valid && finite(p.pose.position);
  // DDS does not order odometry against /clock. Keep a valid plan pending
  // until the node clock catches up; never execute against future odometry.
  if (valid && odom_ && seconds() < last_odom_stamp_) {
    pending_global_plan_ = msg;
    return false;
  }
  if (!valid || !fresh()) {
    RCLCPP_WARN(get_logger(), "Rejected global plan: points=%zu, frame=%s, odometry_age=%.6fs",
                msg.path.poses.size(), msg.path.header.frame_id.c_str(),
                seconds() - last_odom_stamp_);
    halt();
    state("FAILED");
    return false;
  }
  plan_ = msg;
  // A planner's endpoint is not authority to change the requested task goal.
  // In particular, executing a partial route must not report task success.
  if (use_local_planner_) {
    const bool replacing_plan = state_ == "ACTIVE" || state_ == "REPLANNING";
    state(replacing_plan ? "REPLANNING" : "PLANNING");
  } else {
    state("ACTIVE");
    local_plan_pub_->publish(msg);
  }
  return true;
}

void TaskManager::subscribePlanUpdates() {
  subscribe<Plan>("local_plan", [this](const Plan &m) {
    if (!use_optimizer_ && running() && m.task_id == task_id_)
      opt_plan_pub_->publish(m);
  });
  subscribe<Plan>("opt_plan", [this](const Plan &m) {
    if (!running() || m.task_id != task_id_)
      return;
    if (!use_local_planner_ && execution_header_ != m.path.header) {
      execution_header_ = m.path.header;
      trajectory_finished_ = false;
    }
    if (m.hold_position != hold_)
      brake();
    hold_ = m.hold_position;
  });
  if (!use_local_planner_) {
    // With the local stage forwarding, the complete route is one controller plan.
    subscribe<nav_interfaces::msg::NavPlanStatus>(
        "controller/plan_completed", [this](const auto &m) {
          if (running() && !hold_ && m.completed && m.task_id == task_id_ &&
              execution_header_ == m.header)
            trajectory_finished_ = true;
        });
  }
  subscribe<Plan>("global_plan", [this](const Plan &m) {
    if (running() && m.task_id == task_id_)
      acceptPlan(m);
  });
  subscribe<Status>("nav/global_status", [this](const Status &m) {
    if (m.task_id != task_id_)
      return;
    if (use_global_planner_ && (state_ == "PLANNING" || state_ == "REPLANNING") &&
        m.data.rfind("FAILED", 0) == 0) {
      halt();
      state("FAILED");
    }
  });
  subscribe<Status>("nav/optimizer_status", [this](const Status &m) {
    if (m.task_id != task_id_)
      return;
    if (use_optimizer_ && running() && m.data.rfind("FAILED", 0) == 0) {
      halt();
      state("FAILED");
    }
  });
  subscribe<Status>("nav/planner_state", [this](const Status &m) { plannerStatus(m); });
}

void TaskManager::plannerStatus(const Status &msg) {
  if (!use_local_planner_ || !running() || msg.task_id != task_id_)
    return;
  const auto status = msg.data.substr(0, msg.data.find(':'));
  if (status == "FAILED") {
    halt();
    state("FAILED");
  } else if (status == "PLANNING" || status == "BLOCKED" || status == "EMERGENCY_STOP") {
    brake();
    state(status);
  } else if (status == "REPLANNING" && (state_ == "BLOCKED" || state_ == "EMERGENCY_STOP"))
    return;
  else if (status == "ACTIVE" || status == "REPLANNING")
    state(status);
  else if (status == "PLAN_FINISHED")
    state("ACTIVE");
  else if (status == "TRAJECTORY_FINISHED")
    trajectory_finished_ = true;
}
