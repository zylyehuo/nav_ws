#include "pid_go2_controller/closed_loop_controller.hpp"

#include <algorithm>
#include <cmath>

namespace pid_go2_controller {

Eigen::Vector2d ClosedLoopController::clampNorm(const Eigen::Vector2d &value, double max_norm) {
  const double norm = value.norm();
  return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
}

void ClosedLoopController::publishStop(double yaw_rate) {
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
  last_command_world_.setZero();
  last_command_yaw_rate_ = cmd.angular.z;
  cmd_vel_pub_->publish(cmd);
}

void ClosedLoopController::publishExecutionFrozen(bool frozen) {
  std_msgs::msg::Bool msg;
  msg.data = frozen;
  execution_frozen_pub_->publish(msg);
}

void ClosedLoopController::publishReference(const rclcpp::Time &stamp,
                                            const Eigen::Vector3d &pos_des,
                                            const Eigen::Vector3d &vel_des) {
  // No additional traffic or spline evaluation when nobody subscribes.
  if (reference_pub_->get_subscription_count() > 0) {
    nav_msgs::msg::Odometry reference;
    reference.header.stamp = stamp;
    reference.header.frame_id = odom_frame_;
    reference.child_frame_id = odom_frame_; // twist uses world axes here
    reference.pose.pose.position.x = pos_des.x();
    reference.pose.pose.position.y = pos_des.y();
    reference.pose.pose.position.z = pos_des.z();
    reference.pose.pose.orientation.w = 1.0;
    reference.twist.twist.linear.x = vel_des.x();
    reference.twist.twist.linear.y = vel_des.y();
    reference.twist.twist.linear.z = vel_des.z();
    reference_pub_->publish(reference);
  }
}

geometry_msgs::msg::Twist ClosedLoopController::trackingCommand(const Eigen::Vector2d &pos_error,
                                                                Eigen::Vector3d vel_des,
                                                                double yaw_error,
                                                                double progress_rate, double dt,
                                                                double body_yaw) {
  const double position_gain = geometric_path_ ? kp_pos_path_ : kp_pos_;
  if (geometric_path_) {
    const double remaining = (path_points_.back() - odom_pos_).head<2>().norm();
    const double speed = vel_des.head<2>().norm();
    if (speed > 1e-6)
      vel_des *= std::min(1.0, position_gain * remaining / speed);
  }
  // Curvature limits the forward speed on the path. Position feedback
  // must still be able to bring a displaced robot back to that path.
  Eigen::Vector2d velocity_request = vel_des.head<2>() + position_gain * pos_error;
  if (catching_up_ && pos_error.squaredNorm() > 1e-8 && max_acceleration_ > 0.0) {
    // No feedforward while the reference is stationary. Use a closing
    // speed that permits braking within the remaining distance; the
    // ordinary velocity and acceleration limits below still apply.
    const double closing_speed = std::sqrt(2.0 * max_acceleration_ * pos_error.norm());
    velocity_request = closing_speed * pos_error.normalized();
  }
  const double path_speed = vel_des.head<2>().norm();
  if (geometric_path_ && exec_time_ > 1e-9 && exec_time_ < traj_duration_ && path_speed > 1e-6) {
    if (use_path_orientation_) {
      // The speed profile for explicit headings also limits lateral body
      // motion during turns. Apply that budget to the complete request.
      velocity_request = clampNorm(velocity_request, path_speed);
    } else {
      const Eigen::Vector2d tangent = vel_des.head<2>() / path_speed;
      const double forward = velocity_request.dot(tangent);
      if (forward > path_speed)
        velocity_request -= (forward - path_speed) * tangent;
    }
  }
  const Eigen::Vector2d vel_world = clampNorm(velocity_request, std::max(max_vx_, max_vy_));
  const double c = std::cos(body_yaw);
  const double s = std::sin(body_yaw);
  geometry_msgs::msg::Twist command;
  command.linear.x = std::clamp(c * vel_world.x() + s * vel_world.y(), -max_vx_, max_vx_);
  command.linear.y = std::clamp(-s * vel_world.x() + c * vel_world.y(), -max_vy_, max_vy_);
  if (geometric_path_) {
    // Preserve the requested direction when the lateral limit is tighter.
    // Independent clipping rotates the velocity away from the path tangent.
    const double vx = c * vel_world.x() + s * vel_world.y();
    const double vy = -s * vel_world.x() + c * vel_world.y();
    const double scale =
        std::max({1.0, std::abs(vx) / max_vx_, std::abs(vy) / std::max(max_vy_, 1e-6)});
    command.linear.x = vx / scale;
    command.linear.y = vy / scale;
  }
  // Limit translation in fixed axes so yaw changes do not reset the ramp.
  // Replanning keeps this state; explicit stop paths clear it immediately.
  const Eigen::Vector2d requested_world(c * command.linear.x - s * command.linear.y,
                                        s * command.linear.x + c * command.linear.y);
  Eigen::Vector2d limited_world =
      last_command_world_ +
      clampNorm(requested_world - last_command_world_, max_acceleration_ * dt);
  // On a timed path the feedforward can jump on handover. Keep
  // lateral tracking authority while ramping up along the new tangent.
  if (!spline_input_ && !geometric_path_ && path_speed > 0.05 &&
      timed_path_tracking_distance_ > 0.0 && dt > 0.0) {
    const Eigen::Vector2d axis = vel_des.head<2>() / path_speed;
    const Eigen::Vector2d normal(-axis.y(), axis.x());
    const Eigen::Vector2d delta = requested_world - last_command_world_;
    const double budget = max_acceleration_ * dt;
    if (delta.dot(axis) > 0.0 && delta.norm() > budget) {
      // Leave at least half of the squared acceleration budget for
      // forward progress. Braking retains the full vector limiter.
      const double lateral = std::clamp(normal.dot(delta), -budget / std::sqrt(2.0),
                                        budget / std::sqrt(2.0));
      const double forward = std::min(delta.dot(axis),
          std::sqrt(std::max(0.0, budget * budget - lateral * lateral)));
      limited_world = last_command_world_ + forward * axis + lateral * normal;
    }
  }
  // The measured body frame may rotate during the ramp. Hard actuator
  // velocity limits take precedence if their intersection with the world
  // acceleration bound becomes infeasible, just as an explicit stop does.
  command.linear.x = std::clamp(c * limited_world.x() + s * limited_world.y(), -max_vx_, max_vx_);
  command.linear.y = std::clamp(-s * limited_world.x() + c * limited_world.y(), -max_vy_, max_vy_);
  last_command_world_ << c * command.linear.x - s * command.linear.y,
      s * command.linear.x + c * command.linear.y;
  command.angular.z = std::clamp(progress_rate * desiredYawRate(exec_time_) + kp_yaw_ * yaw_error,
                                 -max_vyaw_, max_vyaw_);
  return command;
}

void ClosedLoopController::cmdCallback() {
  const bool may_hold = receive_traj_ && hold_position_ &&
                        (nav_state_ == "PLANNING" || nav_state_ == "EMERGENCY_STOP");
  if (execution_blocked_ && !may_hold) {
    last_update_time_ = now();
    publishExecutionFrozen(true);
    publishStop();
    return;
  }
  // Once completion is acknowledged, settling motion must not reactivate
  // this plan. planCallback clears the latch for the next local segment.
  if (!receive_traj_ || !have_odom_ || completion_sent_) {
    publishExecutionFrozen(false);
    publishStop();
    return;
  }
  // A recoverable stopping plan requests zero motion. Tracking its frozen
  // position would drive back toward the pre-braking pose after momentum
  // carries the robot forward, potentially re-entering the obstacle.
  if (hold_position_) {
    last_update_time_ = now();
    publishExecutionFrozen(false);
    publishStop();
    return;
  }
  const auto current_time = now();
  // A future epoch schedules execution; clamping its age to zero alone
  // would start the trajectory early. Do not report this wait as a stall.
  if (current_time < scheduled_start_time_) {
    publishExecutionFrozen(false);
    publishStop();
    return;
  }
  double dt = (current_time - last_update_time_).seconds();
  if (dt < 0.0 || dt > 0.2)
    dt = 0.0;
  const bool track_timed_path =
      !spline_input_ && !geometric_path_ && timed_path_tracking_distance_ > 0.0;
  // If the body has already advanced, follow its local forward projection
  // before applying the timed path's lead limit.
  if (geometric_path_ || track_timed_path)
    exec_time_ = projectedPathProgress();
  const double t_eval = std::min(exec_time_, traj_duration_);
  Eigen::Vector3d pos_des = desiredPosition(t_eval);
  const double yaw_error = normalizeAngle(estimateDesiredYaw(t_eval, pos_des) - odom_yaw_);
  const double yaw_command = std::clamp(kp_yaw_ * yaw_error, -max_vyaw_, max_vyaw_);
  if (std::abs(yaw_error) > heading_error_threshold_) {
    publishExecutionFrozen(true);
    publishStop(yaw_command);
    last_update_time_ = current_time;
    return;
  }

  // A timed spline can run ahead of the body on a climb. Pause the
  // shared clock and feedforward together, retaining position feedback.
  // A robot ahead of the reference must never be held back by this gate.
  if (spline_input_ && spline_tracking_distance_ > 0.0) {
    const Eigen::Vector2d velocity = desiredVelocity(t_eval).head<2>();
    const double lag = velocity.norm() > 1e-3
                           ? (pos_des - odom_pos_).head<2>().dot(velocity.normalized())
                           : 0.0;
    catching_up_ = lag > spline_tracking_distance_ * (catching_up_ ? 0.75 : 1.0);
  }
  publishExecutionFrozen(catching_up_);
  double progress_rate = catching_up_ ? 0.0 : 1.0;
  if (track_timed_path) {
    // Keep the nominal timing while the body tracks closely. As the
    // measured lag grows, slow the path clock and its feedforward together.
    const double error = (pos_des - odom_pos_).head<2>().norm();
    progress_rate = std::clamp(2.0 * (1.0 - error / timed_path_tracking_distance_), 0.0, 1.0);
  }
  if (!geometric_path_)
    exec_time_ = std::min(traj_duration_, exec_time_ + progress_rate * dt);
  last_update_time_ = current_time;
  pos_des = desiredPosition(exec_time_);
  Eigen::Vector3d vel_des = progress_rate * desiredVelocity(exec_time_);
  publishReference(current_time, pos_des, vel_des);

  const Eigen::Vector2d pos_error = (pos_des - odom_pos_).head<2>();
  // Compare a current reference to a current position estimate. A delayed
  // pose otherwise commands extra forward motion even on a perfectly tracked
  // straight. Never extrapolate stale, unstamped or future measurements.
  Eigen::Vector2d feedback_error = pos_error;
  const double age = (current_time.nanoseconds() - odom_stamp_ns_) * 1e-9;
  double body_yaw = odom_yaw_;
  if (odom_stamp_ns_ > 0 && age > 0.0 && age <= 0.2 && odom_velocity_world_.head<2>().allFinite()) {
    feedback_error -= odom_velocity_world_.head<2>() * age;
    // Rotate the world velocity into the body frame at command time.
    // Some odometry sources omit angular twist. Use the last bounded
    // turn command for this short interval, never across a clock reset.
    if (dt > 0.0)
      body_yaw += last_command_yaw_rate_ * age;
  }
  auto command = trackingCommand(feedback_error, vel_des, yaw_error, progress_rate, dt, body_yaw);
  // A delayed pose can still be inside the finish radius while the
  // robot has already coasted past it. Keep feedback active in that
  // case. An extrapolation alone can never acknowledge completion.
  if ((exec_time_ >= traj_duration_ ||
       (geometric_path_ && (path_points_.back() - odom_pos_).head<2>().norm() < finish_dist_)) &&
      pos_error.norm() < finish_dist_ && feedback_error.norm() < finish_dist_ &&
      (!use_path_orientation_ || std::abs(yaw_error) < 0.05)) {
    command = geometry_msgs::msg::Twist();
    last_command_world_.setZero();
    // A local plan ending is not the same as the navigation goal ending.
    // Echo its identity once so planners can advance their finite horizon.
    nav_interfaces::msg::NavPlanStatus result;
    result.task_id = task_.id();
    result.header = active_header_;
    result.completed = true;
    completed_pub_->publish(result);
    completion_sent_ = true;
  }
  last_command_yaw_rate_ = command.angular.z;
  cmd_vel_pub_->publish(command);
}

} // namespace pid_go2_controller
