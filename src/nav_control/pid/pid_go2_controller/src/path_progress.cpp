#include "pid_go2_controller/closed_loop_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace pid_go2_controller {

// Untimed geometry has no native velocity schedule. Allocate a feasible
// speed profile without moving its points or interpreting publication stamps
// as arrival times. Reserve acceleration for both turning and speed changes.
void ClosedLoopController::preparePathSpeeds() {
  const size_t count = path_points_.size();
  const double acceleration = max_acceleration_ / std::sqrt(2.0);
  path_speeds_.assign(count, max_vx_);
  path_segment_limits_.assign(count - 1, max_vx_);
  for (size_t i = 1; i + 1 < count; ++i) {
    const Eigen::Vector2d a = (path_points_[i] - path_points_[i - 1]).head<2>();
    const Eigen::Vector2d b = (path_points_[i + 1] - path_points_[i]).head<2>();
    const double denominator = a.norm() * b.norm() * (a + b).norm();
    if (denominator <= 0.0) {
      // Zero-length edges are already filtered. An exact reversal requires
      // a stop; small but nonzero straight edges do not imply curvature.
      if (a.dot(b) < 0.0)
        path_speeds_[i] = 0.0;
      continue;
    }
    // Explicit body yaw does not smooth an instantaneous change in
    // travel direction. The velocity slew limiter needs time to remove
    // the difference v * (incoming - outgoing). Reserve half the finish
    // tolerance for that transient: |delta v|^2 / (2 a) <= tolerance / 2.
    if (use_path_orientation_ && finish_dist_ > 0.0 && acceleration > 0.0) {
      const double delta = (a.normalized() - b.normalized()).norm();
      if (delta > 1e-9)
        path_speeds_[i] =
            std::min(path_speeds_[i], std::sqrt(acceleration * finish_dist_) / delta);
    }
    const double curvature = 2.0 * std::abs(a.x() * b.y() - a.y() * b.x()) / denominator;
    if (curvature > 1e-9) {
      path_speeds_[i] = std::min(path_speeds_[i], std::sqrt(acceleration / curvature));
      // Tangent-following requires yaw_rate = speed * curvature.
      // Explicit body-orientation paths can crab and have a separate yaw profile.
      if (!use_path_orientation_)
        path_speeds_[i] = std::min(path_speeds_[i], max_vyaw_ / curvature);
    }
  }
  if (use_path_orientation_) {
    // Bound body-axis translation and yaw over the complete segment, not
    // only at its endpoints. Explicit orientation paths can move sideways.
    const auto max_axis = [](double a, double b, double phase) {
      const double lo = std::min(a, b), hi = std::max(a, b);
      const bool contains_peak = std::ceil((lo - phase) / M_PI) <= std::floor((hi - phase) / M_PI);
      return contains_peak ? 1.0
                           : std::max(std::abs(std::cos(a - phase)), std::abs(std::cos(b - phase)));
    };
    for (size_t i = 0; i + 1 < count; ++i) {
      const Eigen::Vector2d segment = (path_points_[i + 1] - path_points_[i]).head<2>();
      const double distance = segment.norm();
      if (distance < 1e-9)
        continue; // Pure rotation uses its yaw schedule.
      const double yaw_change = normalizeAngle(path_yaws_[i + 1] - path_yaws_[i]);
      const double relative = std::atan2(segment.y(), segment.x()) - path_yaws_[i];
      const double longitudinal = max_axis(relative, relative - yaw_change, 0.0);
      const double lateral = max_axis(relative, relative - yaw_change, M_PI / 2.0);
      double limit = max_vx_;
      if (longitudinal > 1e-9)
        limit = std::min(limit, max_vx_ / longitudinal);
      if (lateral > 1e-9)
        limit = std::min(limit, max_vy_ / lateral);
      if (std::abs(yaw_change) > 1e-9)
        limit = std::min(limit, max_vyaw_ * distance / std::abs(yaw_change));
      path_segment_limits_[i] = limit;
      path_speeds_[i] = std::min(path_speeds_[i], limit);
      path_speeds_[i + 1] = std::min(path_speeds_[i + 1], limit);
    }
  }
  // Starting acceleration is enforced by the command slew limiter.
  // An explicit heading already constrains the first edge in body
  // coordinates. Apply the next corner limit at the corner itself;
  // the backward pass handles braking over the intervening distance.
  path_speeds_.front() = use_path_orientation_ ? path_segment_limits_.front()
      : std::min(path_segment_limits_.front(), count > 2 ? path_speeds_[1] : max_vx_);
  path_speeds_.back() = 0.0;
  for (size_t i = count - 1; i > 0; --i) {
    const double distance = (path_points_[i] - path_points_[i - 1]).head<2>().norm();
    path_speeds_[i - 1] =
        std::min(path_speeds_[i - 1],
                 std::sqrt(path_speeds_[i] * path_speeds_[i] + 2.0 * acceleration * distance));
  }
  for (size_t i = 1; i < count; ++i) {
    const double distance = (path_points_[i] - path_points_[i - 1]).head<2>().norm();
    path_speeds_[i] =
        std::min(path_speeds_[i], std::sqrt(path_speeds_[i - 1] * path_speeds_[i - 1] +
                                            2.0 * acceleration * distance));
  }
}

// Untimed paths have no clock schedule. Track the measured projection;
// timestamps shared by every pose are publication times, not arrival times.
double ClosedLoopController::projectedPathProgress(bool initialize) const {
  if (path_points_.size() == 1)
    return 0.0;
  double best = std::numeric_limits<double>::infinity(), progress = exec_time_;
  const size_t first = initialize ? 0 : pathSegment(exec_time_);
  for (size_t i = first; i + 1 < path_points_.size(); ++i) {
    // Restrict association to the nearby forward portion at crossings.
    if (!initialize && path_times_[i] > exec_time_ + 2.0)
      break;
    const Eigen::Vector2d segment = (path_points_[i + 1] - path_points_[i]).head<2>();
    const double length2 = segment.squaredNorm();
    if (length2 < 1e-12) {
      if (initialize) {
        const double distance = (path_points_[i] - odom_pos_).head<2>().squaredNorm();
        if (distance < best) {
          best = distance;
          progress = path_times_[i];
        }
        continue;
      }
      // A pure rotation has no positional projection. Complete it only
      // when the measured heading reaches its endpoint.
      if (use_path_orientation_ && std::abs(normalizeAngle(path_yaws_[i + 1] - odom_yaw_)) < 0.05)
        progress = path_times_[i + 1];
      break;
    }
    double fraction =
        std::clamp((odom_pos_ - path_points_[i]).head<2>().dot(segment) / length2, 0.0, 1.0);
    double candidate = path_times_[i] + fraction * (path_times_[i + 1] - path_times_[i]);
    if (!initialize && candidate < exec_time_) {
      // A small backwards odometry update must retain the current segment.
      // Skipping it would select the next vertex even when it is far away.
      candidate = exec_time_;
      fraction = std::clamp((candidate - path_times_[i]) / (path_times_[i + 1] - path_times_[i]),
                            0.0, 1.0);
    }
    const double distance =
        ((path_points_[i] + fraction * (path_points_[i + 1] - path_points_[i])) - odom_pos_)
            .head<2>()
            .squaredNorm();
    if (distance < best) {
      best = distance;
      progress = candidate;
    }
  }
  return progress;
}

} // namespace pid_go2_controller
