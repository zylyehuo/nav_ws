#include "pid_go2_controller/closed_loop_controller.hpp"

#include <algorithm>
#include <cmath>

namespace pid_go2_controller {

double ClosedLoopController::normalizeAngle(double angle) {
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}

size_t ClosedLoopController::pathSegment(double t) const {
  auto it = std::upper_bound(path_times_.begin(), path_times_.end(), t);
  return std::min(path_times_.size() - 2,
                  static_cast<size_t>(std::max<std::ptrdiff_t>(0, it - path_times_.begin() - 1)));
}

Eigen::Vector3d ClosedLoopController::desiredPosition(double t) const {
  if (spline_input_)
    return spline_[0].evaluateDeBoorT(t);
  if (path_points_.size() == 1)
    return path_points_.front();
  size_t i = pathSegment(t);
  double ratio = std::clamp((t - path_times_[i]) / (path_times_[i + 1] - path_times_[i]), 0.0, 1.0);
  return path_points_[i] + ratio * (path_points_[i + 1] - path_points_[i]);
}

Eigen::Vector3d ClosedLoopController::desiredVelocity(double t) const {
  // An expired plan holds its endpoint; a nonzero boundary derivative is
  // only valid for a successor trajectory, not indefinite feedforward.
  // Apply the same expiry semantics to PATH and BSPLINE inputs.
  if (t >= traj_duration_)
    return Eigen::Vector3d::Zero();
  if (spline_input_)
    return spline_[1].evaluateDeBoorT(t);
  size_t i = pathSegment(t);
  Eigen::Vector3d velocity =
      (path_points_[i + 1] - path_points_[i]) / (path_times_[i + 1] - path_times_[i]);
  if (geometric_path_) {
    const double fraction =
        std::clamp((t - path_times_[i]) / (path_times_[i + 1] - path_times_[i]), 0.0, 1.0);
    const double distance = (path_points_[i + 1] - path_points_[i]).head<2>().norm();
    const double twice_acceleration = std::sqrt(2.0) * max_acceleration_;
    const double speed_squared =
        std::min({path_segment_limits_[i] * path_segment_limits_[i],
                  path_speeds_[i] * path_speeds_[i] + twice_acceleration * fraction * distance,
                  path_speeds_[i + 1] * path_speeds_[i + 1] +
                      twice_acceleration * (1.0 - fraction) * distance});
    const double speed = std::sqrt(std::max(0.0, speed_squared));
    const double norm = velocity.head<2>().norm();
    if (norm > 1e-9)
      velocity *= speed / norm;
  }
  return velocity;
}

double ClosedLoopController::desiredYawRate(double t) const {
  // Explicit body orientation is part of a PATH plan's execution contract.
  // Its feedforward rate avoids the steady heading lag of P-only tracking.
  // B-splines and tangent-only PATH plans retain their existing yaw law.
  if (spline_input_ || !use_path_orientation_ || t >= traj_duration_)
    return 0.0;
  const size_t i = pathSegment(t);
  const double angle = normalizeAngle(path_yaws_[i + 1] - path_yaws_[i]);
  if (!geometric_path_)
    return angle / (path_times_[i + 1] - path_times_[i]);
  const double distance = (path_points_[i + 1] - path_points_[i]).head<2>().norm();
  // A pure rotation is completed by measured heading feedback.
  if (distance <= 1e-9)
    return 0.0;
  // Geometric progress follows measured position rather than a time schedule.
  // Use its measured forward rate, including acceleration/braking, instead
  // of rotating at the nominal cruise rate while the robot is still starting.
  const Eigen::Vector2d tangent = (path_points_[i + 1] - path_points_[i]).head<2>() / distance;
  const double progress_speed = std::max(0.0, odom_velocity_world_.head<2>().dot(tangent));
  return angle * progress_speed / distance;
}

double ClosedLoopController::estimateDesiredYaw(double t_cur,
                                                const Eigen::Vector3d &pos_des) const {
  if (!spline_input_ && path_points_.size() == 1) {
    if (use_path_orientation_)
      return path_yaws_.front();
    const Eigen::Vector2d offset = (pos_des - odom_pos_).head<2>();
    return offset.norm() < finish_dist_ ? odom_yaw_ : std::atan2(offset.y(), offset.x());
  }
  if (!spline_input_ && use_path_orientation_) {
    const auto i = pathSegment(t_cur);
    if (geometric_path_ && (path_points_[i + 1] - path_points_[i]).head<2>().squaredNorm() < 1e-12)
      return path_yaws_[i + 1];
    const double ratio =
        std::clamp((t_cur - path_times_[i]) / (path_times_[i + 1] - path_times_[i]), 0.0, 1.0);
    return normalizeAngle(path_yaws_[i] +
                          ratio * normalizeAngle(path_yaws_[i + 1] - path_yaws_[i]));
  }
  // A timed XY path may traverse a tight cusp very slowly. A spatial
  // preview keeps the body pointed along the route beyond that cusp.
  if (!spline_input_ && !geometric_path_ && heading_preview_distance_ > 0.0) {
    const double distance_squared = heading_preview_distance_ * heading_preview_distance_;
    const auto segment = pathSegment(t_cur);
    Eigen::Vector2d direction = Eigen::Vector2d::Zero();
    for (std::size_t i = segment + 1; i < path_points_.size(); ++i) {
      direction = (path_points_[i] - pos_des).head<2>();
      if (direction.squaredNorm() >= distance_squared)
        break;
    }
    // A truncated path can end inside the preview distance. Use its
    // remaining chord, and hold the measured yaw at the endpoint.
    return direction.squaredNorm() < 1e-4 ? odom_yaw_ : std::atan2(direction.y(), direction.x());
  }
  // Untimed path coordinates use distance/max_vx, not execution time.
  // Convert the time preview using the speed scheduled on this curve.
  const double preview = geometric_path_
                             ? time_forward_ * desiredVelocity(t_cur).head<2>().norm() / max_vx_
                             : time_forward_;
  const double t_look = std::min(traj_duration_, t_cur + preview);
  Eigen::Vector3d direction = desiredPosition(t_look) - pos_des;
  if (direction.head<2>().squaredNorm() < 1e-4)
    direction = desiredVelocity(t_cur);
  return direction.head<2>().squaredNorm() < 1e-4 ? odom_yaw_
                                                  : std::atan2(direction.y(), direction.x());
}

} // namespace pid_go2_controller
