#include <stdexcept>
#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <rclcpp/create_timer.hpp>
#include <std_msgs/msg/header.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <limits>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_trajectory/uniform_bspline.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.hpp>

namespace pid_go2_controller {
class ClosedLoopController : public rclcpp::Node {
  nav_interfaces::TaskGate task_;

public:
  ClosedLoopController() : Node("pid_go2_controller") {
    time_forward_ = declare_parameter<double>("time_forward", 0.8);
    heading_preview_distance_ = declare_parameter<double>("heading_preview_distance", 0.0);
    if (!std::isfinite(heading_preview_distance_) || heading_preview_distance_ < 0.0)
      throw std::invalid_argument("heading_preview_distance must be finite and nonnegative");
    timed_path_tracking_distance_ = declare_parameter<double>("timed_path_tracking_distance", 0.0);
    if (!std::isfinite(timed_path_tracking_distance_) || timed_path_tracking_distance_ < 0.0)
      throw std::invalid_argument("timed_path_tracking_distance must be finite and nonnegative");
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
        "opt_plan", 10,
        std::bind(&ClosedLoopController::planCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&ClosedLoopController::odomCallback, this, std::placeholders::_1));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 20);
    reference_pub_ =
        create_publisher<nav_msgs::msg::Odometry>("controller/reference", rclcpp::SensorDataQoS());
    completed_pub_ =
        create_publisher<nav_interfaces::msg::NavPlanStatus>("controller/plan_completed", 10);
    execution_frozen_pub_ =
        create_publisher<std_msgs::msg::Bool>("controller/execution_frozen", 10);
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

private:
  rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr stop_sub_;

  static double normalizeAngle(double angle) {
    while (angle > M_PI)
      angle -= 2.0 * M_PI;
    while (angle < -M_PI)
      angle += 2.0 * M_PI;
    return angle;
  }

  static Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm) {
    const double norm = value.norm();
    return (norm <= max_norm || norm < 1e-6) ? value : value / norm * max_norm;
  }

  double estimateDesiredYaw(double t_cur, const Eigen::Vector3d &pos_des) const {
    if (!spline_input_ && path_points_.size() == 1) {
      if (use_path_orientation_)
        return path_yaws_.front();
      const Eigen::Vector2d offset = (pos_des - odom_pos_).head<2>();
      return offset.norm() < finish_dist_ ? odom_yaw_ : std::atan2(offset.y(), offset.x());
    }
    if (!spline_input_ && use_path_orientation_) {
      const auto i = pathSegment(t_cur);
      if (geometric_path_ &&
          (path_points_[i + 1] - path_points_[i]).head<2>().squaredNorm() < 1e-12)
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

  void publishStop(double yaw_rate = 0.0) {
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::clamp(yaw_rate, -max_vyaw_, max_vyaw_);
    last_command_world_.setZero();
    cmd_vel_pub_->publish(cmd);
  }

  void publishExecutionFrozen(bool frozen) {
    std_msgs::msg::Bool msg;
    msg.data = frozen;
    execution_frozen_pub_->publish(msg);
  }

  void planCallback(const nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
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
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr msg) {
    receive_traj_ = false;
    path_points_.clear();
    path_times_.clear();
    path_speeds_.clear();
    path_yaws_.clear();
    if (msg->poses.empty() || max_vx_ <= 0 || !have_odom_ ||
        msg->header.frame_id != odom_frame_) {
      publishStop();
      return;
    }
    const auto stamp_ns = [](const builtin_interfaces::msg::Time &t) {
      return int64_t(t.sec) * 1000000000LL + t.nanosec;
    };
    const int64_t origin = stamp_ns(msg->poses.front().header.stamp);
    // Equal timestamps denote an untimed geometric path. Otherwise all times
    // must increase strictly; never silently discard a malformed schedule.
    const bool timed = std::any_of(msg->poses.begin(), msg->poses.end(), [&](const auto &p) {
      return stamp_ns(p.header.stamp) != origin;
    });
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
      const double t =
          timed ? (stamp_ns(pose.header.stamp) - origin) * 1e-9
                : (path_points_.empty()
                       ? 0.0
                       : path_times_.back() +
                             std::max(distance / max_vx_, angle / std::max(max_vyaw_, 1e-6)));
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

  // Untimed geometry has no native velocity schedule. Allocate a feasible
  // speed profile without moving its points or interpreting publication stamps
  // as arrival times. Reserve acceleration for both turning and speed changes.
  void preparePathSpeeds() {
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
      const double curvature = 2.0 * std::abs(a.x() * b.y() - a.y() * b.x()) / denominator;
      if (curvature > 1e-9) {
        path_speeds_[i] = std::min(max_vx_, std::sqrt(acceleration / curvature));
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
        const bool contains_peak =
            std::ceil((lo - phase) / M_PI) <= std::floor((hi - phase) / M_PI);
        return contains_peak
                   ? 1.0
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
    path_speeds_.front() =
        std::min(path_segment_limits_.front(), count > 2 ? path_speeds_[1] : max_vx_);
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
  double projectedPathProgress(bool initialize = false) const {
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

  size_t pathSegment(double t) const {
    auto it = std::upper_bound(path_times_.begin(), path_times_.end(), t);
    return std::min(path_times_.size() - 2,
                    static_cast<size_t>(std::max<std::ptrdiff_t>(0, it - path_times_.begin() - 1)));
  }
  Eigen::Vector3d desiredPosition(double t) const {
    if (spline_input_)
      return spline_[0].evaluateDeBoorT(t);
    if (path_points_.size() == 1)
      return path_points_.front();
    size_t i = pathSegment(t);
    double ratio =
        std::clamp((t - path_times_[i]) / (path_times_[i + 1] - path_times_[i]), 0.0, 1.0);
    return path_points_[i] + ratio * (path_points_[i + 1] - path_points_[i]);
  }
  Eigen::Vector3d desiredVelocity(double t) const {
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

  double desiredYawRate(double t) const {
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

  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    odom_frame_ = msg->header.frame_id;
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

  void cmdCallback() {
    const bool may_hold = receive_traj_ && hold_position_ &&
                          (nav_state_ == "PLANNING" || nav_state_ == "EMERGENCY_STOP");
    if (execution_blocked_ && !may_hold) {
      last_update_time_ = now();
      publishExecutionFrozen(true);
      publishStop();
      return;
    }
    if (!receive_traj_ || !have_odom_) {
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
    const bool track_timed_path = !spline_input_ && !geometric_path_ && timed_path_tracking_distance_ > 0.0;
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

    publishExecutionFrozen(false);
    double progress_rate = 1.0;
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
    // Optional observation of the exact reference used by the feedback law.
    // No additional traffic or spline evaluation when nobody subscribes.
    if (reference_pub_->get_subscription_count() > 0) {
      nav_msgs::msg::Odometry reference;
      reference.header.stamp = current_time;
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
    const double position_gain = geometric_path_ ? kp_pos_path_ : kp_pos_;
    if (geometric_path_) {
      const double remaining = (path_points_.back() - odom_pos_).head<2>().norm();
      const double speed = vel_des.head<2>().norm();
      if (speed > 1e-6)
        vel_des *= std::min(1.0, position_gain * remaining / speed);
    }
    const Eigen::Vector2d pos_error(pos_des.x() - odom_pos_.x(), pos_des.y() - odom_pos_.y());
    // Curvature limits the forward speed on the path. Position feedback
    // must still be able to bring a displaced robot back to that path.
    Eigen::Vector2d velocity_request = vel_des.head<2>() + position_gain * pos_error;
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
    const double c = std::cos(odom_yaw_);
    const double s = std::sin(odom_yaw_);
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
    const Eigen::Vector2d limited_world =
        last_command_world_ +
        clampNorm(requested_world - last_command_world_, max_acceleration_ * dt);
    // The measured body frame may rotate during the ramp. Hard actuator
    // velocity limits take precedence if their intersection with the world
    // acceleration bound becomes infeasible, just as an explicit stop does.
    command.linear.x = std::clamp(c * limited_world.x() + s * limited_world.y(), -max_vx_, max_vx_);
    command.linear.y =
        std::clamp(-s * limited_world.x() + c * limited_world.y(), -max_vy_, max_vy_);
    last_command_world_ << c * command.linear.x - s * command.linear.y,
        s * command.linear.x + c * command.linear.y;
    command.angular.z =
        std::clamp(progress_rate * desiredYawRate(exec_time_) + kp_yaw_ * yaw_error, -max_vyaw_, max_vyaw_);
    if ((exec_time_ >= traj_duration_ ||
         (geometric_path_ && (path_points_.back() - odom_pos_).head<2>().norm() < finish_dist_)) &&
        pos_error.norm() < finish_dist_ && (!use_path_orientation_ || std::abs(yaw_error) < 0.05)) {
      command = geometry_msgs::msg::Twist();
      last_command_world_.setZero();
      // A local plan ending is not the same as the navigation goal ending.
      // Echo its identity once so planners can advance their finite horizon.
      if (!completion_sent_) {
        nav_interfaces::msg::NavPlanStatus result;
        result.task_id = task_.id();
        result.header = active_header_;
        result.completed = true;
        completed_pub_->publish(result);
        completion_sent_ = true;
      }
    }
    cmd_vel_pub_->publish(command);
  }

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr reference_pub_;
  nav_interfaces::msg::NavPlan::ConstSharedPtr pending_plan_;
  rclcpp::Publisher<nav_interfaces::msg::NavPlanStatus>::SharedPtr completed_pub_;
  std_msgs::msg::Header active_header_;
  bool completion_sent_{false};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr execution_frozen_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  std::string odom_frame_;
  std::vector<Eigen::Vector3d> path_points_;
  std::vector<double> path_times_;
  std::vector<double> path_speeds_;
  std::vector<double> path_segment_limits_;
  rclcpp::Subscription<nav_interfaces::msg::NavPlan>::SharedPtr plan_sub_;
  std::vector<nav_trajectory::UniformBspline> spline_;
  bool spline_input_{false};
  bool geometric_path_{false};
  bool use_path_orientation_{false};
  std::vector<double> path_yaws_;
  bool receive_traj_{false};
  bool execution_blocked_{false};
  bool hold_position_{false};
  std::string nav_state_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  bool have_odom_{false};
  double traj_duration_{0.0};
  Eigen::Vector3d odom_velocity_world_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  double odom_yaw_{0.0};
  double exec_time_{0.0};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time scheduled_start_time_{0, 0, RCL_ROS_TIME};
  double time_forward_, heading_preview_distance_, heading_error_threshold_, kp_pos_, kp_pos_path_, kp_yaw_;
  double max_vx_, max_vy_, max_vyaw_, finish_dist_;
  double max_acceleration_;
  double timed_path_tracking_distance_;
  Eigen::Vector2d last_command_world_{Eigen::Vector2d::Zero()};
};
} // namespace pid_go2_controller

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<pid_go2_controller::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
