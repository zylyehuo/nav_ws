// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "nav_core/task_manager.hpp"

void TaskManager::configureVisualization() {
  const auto durable = rclcpp::QoS(1).transient_local();
  goal_vis_pub_ = create_publisher<Marker>("nav/goal/visualization", durable);
  points_pub_ = create_publisher<Marker>("global_plan/points", durable);
  for (const std::string key : {"global_plan", "local_plan", "opt_plan"}) {
    vis_[key] = create_publisher<Path>(key + "/visualization", durable);
    subscribe<Plan>(key, [this, key](const Plan &m) {
      if (m.task_id != task_id_ || !running())
        return;
      vis_.at(key)->publish(m.path);
      if (key == "global_plan")
        showPoints(m.path);
    });
  }
}

void TaskManager::showGoal() {
  Marker m;
  m.header.frame_id = global_frame_;
  m.header.stamp = now();
  m.ns = "nav_goal";
  m.id = 0;
  m.type = Marker::SPHERE;
  m.action = goal_ ? Marker::ADD : Marker::DELETE;
  m.pose.orientation.w = 1.;
  if (goal_)
    m.pose.position = goal_->pose.position;
  m.scale.x = m.scale.y = m.scale.z = .25;
  m.color.r = m.color.g = m.color.b = m.color.a = 1.;
  goal_vis_pub_->publish(m);
}

void TaskManager::showPoints(const Path &path) {
  Marker m;
  m.header = path.header;
  m.ns = "global_plan_samples";
  m.type = Marker::SPHERE_LIST;
  m.action = path.poses.empty() ? Marker::DELETE : Marker::ADD;
  m.pose.orientation.w = 1.;
  m.scale.x = m.scale.y = m.scale.z = .12;
  m.color.r = m.color.g = m.color.b = m.color.a = 1.;
  double accumulated = 0.;
  const geometry_msgs::msg::Point *previous = nullptr;
  for (const auto &pose : path.poses) {
    const auto &p = pose.pose.position;
    if (previous)
      accumulated += distance(p, *previous);
    if (!previous || accumulated >= .5) {
      m.points.push_back(p);
      accumulated = 0.;
    }
    previous = &p;
  }
  if (!path.poses.empty() && m.points.back() != path.poses.back().pose.position)
    m.points.push_back(path.poses.back().pose.position);
  points_pub_->publish(m);
}

void TaskManager::clearDisplay() {
  Path path;
  path.header.frame_id = global_frame_;
  path.header.stamp = now();
  showPoints(path);
  for (auto &item : vis_)
    item.second->publish(path);
}
