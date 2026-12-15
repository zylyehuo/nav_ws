#include "pid_go2_controller/closed_loop_controller.hpp"

#include <algorithm>
#include <cmath>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace pid_go2_controller {

void ClosedLoopController::planCallback(const nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
  if (!task_.accept(msg->task_id))
    return;
  pending_plan_.reset();
  receive_traj_ = false;
  // Plan and odometry subscriptions have no cross-topic delivery order.
  // Keep the newest task's input until its coordinate frame can be checked.
  if (!have_odom_) {
    pending_plan_ = msg;
    publishStop();
    return;
  }
  hold_position_ = false;
  completion_sent_ = false;
  active_header_ = msg->path.header;
  spline_input_ = false;
  catching_up_ = false;
  geometric_path_ = false;
  use_path_orientation_ = msg->use_path_orientation;
  if (msg->hold_position) {
    // Never let a moving plan bypass the stopping gate.
    const auto &points = msg->control_points;
    const auto &poses = msg->path.poses;
    if (msg->representation == nav_interfaces::msg::NavPlan::BSPLINE) {
      if (points.empty()) {
        publishStop();
        return;
      }
      for (const auto &p : points)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            p.x != points.front().x || p.y != points.front().y || p.z != points.front().z) {
          publishStop();
          return;
        }
    } else if (msg->representation == nav_interfaces::msg::NavPlan::PATH) {
      if (poses.empty() || !have_odom_ || msg->path.header.frame_id != odom_frame_) {
        publishStop();
        return;
      }
      const auto &first = poses.front().pose.position;
      for (const auto &pose : poses) {
        const auto &p = pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.x != first.x ||
            p.y != first.y || p.z != first.z) {
          publishStop();
          return;
        }
      }
      path_points_ = {Eigen::Vector3d(first.x, first.y, first.z),
                      Eigen::Vector3d(first.x, first.y, first.z)};
      path_times_ = {0.0, 1.0};
      traj_duration_ = 1.0;
      exec_time_ = 0.0;
      use_path_orientation_ = false;
      last_update_time_ = now();
      hold_position_ = true;
      receive_traj_ = true;
      return;
    }
    hold_position_ = true;
  }
  if (msg->representation == nav_interfaces::msg::NavPlan::PATH) {
    pathCallback(std::make_shared<nav_msgs::msg::Path>(msg->path));
    return;
  }
  if (msg->representation != nav_interfaces::msg::NavPlan::BSPLINE || !have_odom_ ||
      msg->path.header.frame_id != odom_frame_ || msg->degree < 1 ||
      msg->control_points.size() <= msg->degree ||
      msg->knots.size() != msg->control_points.size() + msg->degree + 1) {
    publishStop();
    return;
  }
  Eigen::MatrixXd points(3, msg->control_points.size());
  for (size_t i = 0; i < msg->control_points.size(); ++i) {
    const auto &p = msg->control_points[i];
    points.col(i) << p.x, p.y, p.z;
  }
  Eigen::VectorXd knots(msg->knots.size());
  for (size_t i = 0; i < msg->knots.size(); ++i) {
    knots(i) = msg->knots[i];
    if (!std::isfinite(knots(i)) || (i && knots(i) < knots(i - 1))) {
      publishStop();
      return;
    }
  }
  if (!points.allFinite() || knots(points.cols()) <= knots(msg->degree)) {
    publishStop();
    return;
  }
  // The derivative denominator must be nonzero, including endpoint knots.
  for (size_t i = 0; i + 1 < msg->control_points.size(); ++i)
    if (knots(i + msg->degree + 1) <= knots(i + 1)) {
      publishStop();
      return;
    }
  nav_trajectory::UniformBspline position(points, msg->degree, 0.1);
  position.setKnot(knots);
  spline_ = {position, position.getDerivative()};
  traj_duration_ = position.getTimeSum();
  last_update_time_ = now();
  // NavPlan's header carries the trajectory epoch, not its receipt time.
  // Preserve transit time when replacing a moving spline; subsequent
  // execution pauses still use the shared execution_frozen protocol.
  const rclcpp::Time start_time(msg->path.header.stamp, get_clock()->get_clock_type());
  exec_time_ = std::clamp((last_update_time_ - start_time).seconds(), 0.0, traj_duration_);
  scheduled_start_time_ = start_time;
  if (last_update_time_ < scheduled_start_time_)
    last_update_time_ = scheduled_start_time_;
  spline_input_ = true;
  receive_traj_ = true;
}

// Geometric-path representation supports planners without a spline output.
void ClosedLoopController::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg) {
  receive_traj_ = false;
  path_points_.clear();
  path_times_.clear();
  path_speeds_.clear();
  path_yaws_.clear();
  if (msg->poses.empty() || max_vx_ <= 0 || !have_odom_ || msg->header.frame_id != odom_frame_) {
    publishStop();
    return;
  }
  const auto stamp_ns = [](const builtin_interfaces::msg::Time &t) {
    return int64_t(t.sec) * 1000000000LL + t.nanosec;
  };
  const int64_t origin = stamp_ns(msg->poses.front().header.stamp);
  // Equal timestamps denote an untimed geometric path. Otherwise all times
  // must increase strictly; never silently discard a malformed schedule.
  const bool timed = std::any_of(msg->poses.begin(), msg->poses.end(),
                                 [&](const auto &p) { return stamp_ns(p.header.stamp) != origin; });
  geometric_path_ = !timed;
  for (const auto &pose : msg->poses) {
    Eigen::Vector3d point(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
    if (!point.allFinite() ||
        (!pose.header.frame_id.empty() && pose.header.frame_id != msg->header.frame_id)) {
      publishStop();
      return;
    }
    double yaw = 0.0;
    if (use_path_orientation_) {
      const auto &q = pose.pose.orientation;
      const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if (!std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {
        publishStop();
        return;
      }
      yaw = tf2::getYaw(q);
    }
    const double distance = path_points_.empty() ? 0.0 : (point - path_points_.back()).norm();
    const double angle = !use_path_orientation_ || path_yaws_.empty()
                             ? 0.0
                             : std::abs(normalizeAngle(yaw - path_yaws_.back()));
    if (!timed && !path_points_.empty() && distance < 1e-8 && angle < 1e-8)
      continue;
    // Preserve pure rotation segments in an orientation-constrained path.
    const double t = timed
                         ? (stamp_ns(pose.header.stamp) - origin) * 1e-9
                         : (path_points_.empty()
                                ? 0.0
                                : path_times_.back() + std::max(distance / max_vx_,
                                                                angle / std::max(max_vyaw_, 1e-6)));
    if (!path_times_.empty() && t <= path_times_.back()) {
      publishStop();
      return;
    }
    if (use_path_orientation_)
      path_yaws_.push_back(yaw);
    path_times_.push_back(t);
    path_points_.push_back(point);
  }
  if (path_points_.size() == 1 && msg->poses.size() > 1) {
    publishStop();
    return;
  }
  if (geometric_path_ && path_points_.size() > 1)
    preparePathSpeeds();
  traj_duration_ = path_times_.back();
  last_update_time_ = now();
  // A timed path carries an execution epoch, just like a B-spline.
  // Untimed geometry instead starts from the measured path projection.
  const rclcpp::Time start_time(msg->header.stamp, get_clock()->get_clock_type());
  exec_time_ =
      timed ? std::clamp((last_update_time_ - start_time).seconds(), 0.0, traj_duration_) : 0.0;
  scheduled_start_time_ = timed ? start_time : last_update_time_;
  if (last_update_time_ < scheduled_start_time_)
    last_update_time_ = scheduled_start_time_;
  if (geometric_path_)
    exec_time_ = projectedPathProgress(true);
  receive_traj_ = true;
}

} // namespace pid_go2_controller
