#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <rclcpp/create_timer.hpp>
#include <std_msgs/msg/header.hpp>
// Nav interface integration. Copyright (c) 2026 Yiliang Zhou.
#include <Eigen/Geometry>
#include <algorithm>
#include <random>
#include <map>
#include <traj_utils/polynomial_traj.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <plan_manage/planner_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
using Plan = nav_interfaces::msg::NavPlan;
class LocalPlanner : public rclcpp::Node {
  nav_interfaces::TaskGate task_;
  ego_planner::PlannerInterface planner_;
  nav_msgs::msg::Odometry odom_;
  geometry_msgs::msg::PoseStamped goal_;
  sensor_msgs::msg::PointCloud2::SharedPtr cloud_;
  struct ObservedCell {
    ego_planner::ObstacleInfo point;
    double stamp;
  };
  std::map<std::pair<long, long>, ObservedCell> observed_cells_;
  double last_observation_ = -1.0;
  bool have_odom_ = false, have_goal_ = false;
  Plan active_plan_;
  Plan last_successful_plan_;
  std::size_t active_prefix_end_ = 0;
  bool needs_replan_ = true;
  bool use_reference_path_ = false;
  std::string debug_input_directory_;
  std::size_t planning_attempt_ = 0;
  std::vector<Eigen::Vector3d> route_;
  unsigned int failed_initializations_ = 0;
  std::mt19937 random_{std::random_device{}()};
  double max_acceleration_;

  rclcpp::Subscription<Plan>::SharedPtr reference_sub_;

  // Match trajectory_publisher.cpp: discretize the retained route, select
  // its nearest sample, prepend the measured pose, then discretize again.
  // This is planner-private guidance; it does not publish a global_plan.
  // Upstream issue #3 recommends 0.4 m fitting samples for distorted curves.
  // Use the same spacing in both passes; otherwise the first pass preserves
  // shorter segments and the second pass cannot increase their spacing.
  static constexpr double kReferenceSpacing = 0.4;
  static constexpr double kObservationRadius = 10.0;
  static std::vector<Eigen::Vector3d> discretize(const std::vector<Eigen::Vector3d> &path) {
    // Redundant collinear vertices must not change the fitting resolution.
    // For example, a global route sampled every 0.5 m otherwise becomes
    // 0.25 m after ceil(0.5 / 0.4), unlike the identical two-endpoint line.
    std::vector<Eigen::Vector3d> vertices;
    for (const auto &point : path) {
      if (!vertices.empty() && (point - vertices.back()).norm() < 1e-6)
        continue;
      while (vertices.size() >= 2) {
        const Eigen::Vector3d a = vertices.back() - vertices[vertices.size() - 2];
        const Eigen::Vector3d b = point - vertices.back();
        if (a.dot(b) < 0.0 || a.cross(b).norm() > 1e-9 * a.norm() * b.norm())
          break;
        vertices.pop_back();
      }
      vertices.push_back(point);
    }
    if (vertices.empty())
      return {};
    std::vector<Eigen::Vector3d> result{vertices.front()};
    for (std::size_t i = 1; i < vertices.size(); ++i) {
      const Eigen::Vector3d delta = vertices[i] - vertices[i - 1];
      const double length = delta.norm();
      if (length < 1e-6)
        continue;
      // Preserve every nonzero segment, including spacing minus floating-point epsilon.
      // Truncating length/spacing dropped samples on the second pass and
      // stretched a 50-point reference beyond the 50 m local map.
      const int count = std::max(1, static_cast<int>(std::ceil(length / kReferenceSpacing - 1e-9)));
      for (int j = 1; j <= count; ++j) {
        const double fraction = static_cast<double>(j) / count;
        result.push_back(vertices[i - 1] + fraction * delta);
      }
    }
    return result;
  }

  bool segmentFree(const Eigen::Vector2d &a, const Eigen::Vector2d &b) {
    const int steps = std::max(1, static_cast<int>(std::ceil(2.0 * (b - a).norm() / resolution_)));
    for (int i = 0; i <= steps; ++i) {
      const Eigen::Vector2d point = a + (b - a) * (static_cast<double>(i) / steps);
      if (planner_.occupied(point.x(), point.y())) return false;
    }
    return true;
  }

  // A point goal does not supply the hand-drawn reference of the vehicle
  // demo. Use this planner's own 2D A* to seed its rebound optimizer when
  // the short reference cuts through a pillar. Only visible shortcuts are
  // retained; the controller always receives the optimized spline.
  std::vector<Eigen::Vector3d> localGuide(const Eigen::Vector3d &start,
                                          const Eigen::Vector3d &target) {
    const auto path = planner_.searchGuide(start.head<2>(), target.head<2>(), resolution_);
    if (path.empty()) return {};
    std::vector<Eigen::Vector2d> points{start.head<2>()};
    points.insert(points.end(), path.begin(), path.end());
    points.push_back(target.head<2>());
    std::vector<Eigen::Vector3d> bends{start};
    std::size_t current = 0;
    while (current + 1 < points.size()) {
      auto next = points.size() - 1;
      while (next > current && !segmentFree(points[current], points[next])) --next;
      if (next == current) return {};
      bends.emplace_back(points[next].x(), points[next].y(), 0.0);
      current = next;
    }
    return discretize(bends);
  }

  std::vector<Eigen::Vector3d> routeReference(const Eigen::Vector3d &start) {
    std::vector<Eigen::Vector3d> vertices{start};
    if (!use_reference_path_) {
      // As in EGO's getLocalTarget(), select a forward target on the
      // original goal reference independently of the local avoidance curve.
      const Eigen::Vector3d segment = route_.back() - route_.front();
      const double distance = segment.norm();
      if (distance < 1e-6)
        return {};
      const Eigen::Vector3d direction = segment / distance;
      const double projection = std::clamp((start - route_.front()).dot(direction), 0.0, distance);
      const Eigen::Vector3d nearest = route_.front() + projection * direction;
      const double offset_squared = (nearest - start).squaredNorm();
      const double advance = std::sqrt(std::max(0.0, horizon_ * horizon_ - offset_squared));
      Eigen::Vector3d target = nearest + direction * std::min(advance, distance - projection);
      // The 2D rebound optimizer fixes its last three control points. A
      // temporary target inside an occupied cell cannot represent a valid
      // endpoint. Move along the supplied direction, within observed range.
      if ((target - route_.back()).norm() > kReferenceSpacing &&
          planner_.occupied(target.x(), target.y())) {
        for (double step = kReferenceSpacing; step < kObservationRadius; step += kReferenceSpacing) {
          const Eigen::Vector3d candidate = target + step * direction;
          if ((candidate - start).norm() >= kObservationRadius ||
              (route_.back() - candidate).dot(direction) < 0.0)
            break;
          if (!planner_.occupied(candidate.x(), candidate.y())) {
            target = candidate;
            break;
          }
        }
      }

      // Preserve the immediately executable bend for handover. Carrying the
      // entire old detour into each fit makes the reference drift sideways.
      std::size_t nearest_index = 0;
      const auto end = safePrefixEnd(active_plan_, start, &nearest_index);
      const double handover = std::min(stopping_distance_, (target - start).norm() * 0.5);
      double remaining = handover;
      Eigen::Vector3d anchor = start;
      for (auto i = nearest_index; i < end && remaining > 1e-6; ++i) {
        const auto &p = active_plan_.path.poses[i].pose.position;
        const Eigen::Vector3d edge = Eigen::Vector3d(p.x, p.y, 0.0) - anchor;
        const double length = edge.norm();
        if (length > 1e-6) {
          const double step = std::min(length, remaining);
          anchor += (step / length) * edge;
          remaining -= step;
        }
      }
      if ((anchor - start).norm() >= kReferenceSpacing)
        vertices.push_back(anchor);
      vertices.push_back(target);
    } else {
      const auto sampled = discretize(route_);
      const Eigen::Vector3d body(start.x(), start.y(), odom_.pose.pose.position.z);
      auto nearest = std::min_element(sampled.begin(), sampled.end(), [&](const auto &a, const auto &b) {
        return (a - body).squaredNorm() < (b - body).squaredNorm();
      });
      double advance = (*nearest - body).norm();
      while (nearest + 1 != sampled.end() && advance > 0.0) {
        advance -= (*(nearest + 1) - *nearest).norm();
        ++nearest;
      }
      // Match the route in XYZ before supplying the native optimizer with XY.
      for (; nearest != sampled.end(); ++nearest)
        vertices.emplace_back(nearest->x(), nearest->y(), 0.0);
    }
    auto reference = discretize(vertices);
    if (reference.size() > 50)
      reference.resize(50);
    // Keep the existing cubic-fitting minimum near the final goal.
    while (reference.size() < 5 && reference.size() >= 2) {
      std::size_t longest = 0;
      for (std::size_t i = 1; i + 1 < reference.size(); ++i)
        if ((reference[i + 1] - reference[i]).squaredNorm() >
            (reference[longest + 1] - reference[longest]).squaredNorm())
          longest = i;
      const Eigen::Vector3d middle = (reference[longest] + reference[longest + 1]) * 0.5;
      reference.insert(reference.begin() + longest + 1, middle);
    }
    return reference;
  }
  // EGO-Swarm planner_manager.cpp polynomial restart. Its horizontal
  // displacement survives projection to XY; its vertical displacement does not.
  std::vector<Eigen::Vector3d> retryReference(const Eigen::Vector3d &start,
                                               const Eigen::Vector3d &velocity,
                                               const Eigen::Vector3d &target) {
    const Eigen::Vector3d delta = target - start;
    const double distance = delta.norm();
    if (distance < 1e-6)
      return {};
    const Eigen::Vector3d normal(-delta.y() / distance, delta.x() / distance, 0.0);
    const double amplitude = 0.8 * distance * (0.989 - 0.978 / (failed_initializations_ + 0.989));
    const double offset = std::uniform_real_distribution<double>(-0.5, 0.5)(random_) * amplitude;
    Eigen::MatrixXd points(3, 3);
    points.col(0) = start;
    points.col(1) = 0.5 * (start + target) + offset * normal;
    points.col(2) = target;
    const double duration = distance < 2.0 * stopping_distance_
                                ? std::sqrt(distance / max_acceleration_)
                                : (distance - 2.0 * stopping_distance_) / vmax_ +
                                      2.0 * vmax_ / max_acceleration_;
    const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
    auto poly = PolynomialTraj::minSnapTraj(points, velocity, zero, zero, zero,
                                            Eigen::Vector2d::Constant(duration / 2.0));
    poly.init();
    std::vector<Eigen::Vector3d> reference;
    for (int intervals = 6;; intervals *= 2) {
      reference.clear();
      bool too_far = false;
      for (int i = 0; i <= intervals; ++i) {
        const Eigen::Vector3d p = poly.evaluate(duration * i / intervals);
        if (!reference.empty() && (p - reference.back()).norm() > 1.5 * kReferenceSpacing)
          too_far = true;
        reference.push_back(p);
      }
      if (!too_far)
        return reference;
    }
  }

  // Check every edge from the measured pose against the current planning grid.
  // The optimizer can return a curve whose distant portion is occupied.
  std::size_t safePrefixEnd(const Plan &plan, const Eigen::Vector3d &start,
                            std::size_t *nearest_index = nullptr) {
    const auto &poses = plan.path.poses;
    if (poses.size() < 2)
      return 0;
    auto xy = [](const geometry_msgs::msg::PoseStamped &pose) {
      return Eigen::Vector2d(pose.pose.position.x, pose.pose.position.y);
    };
    std::size_t nearest = 0;
    for (std::size_t i = 1; i < poses.size(); ++i)
      if ((xy(poses[i]) - start.head<2>()).squaredNorm() <
          (xy(poses[nearest]) - start.head<2>()).squaredNorm())
        nearest = i;
    if (nearest_index)
      *nearest_index = nearest;
    Eigen::Vector2d previous = start.head<2>();
    std::size_t end = nearest;
    double remaining = 0.0;
    for (; end < poses.size(); ++end) {
      const Eigen::Vector2d point = xy(poses[end]);
      const double length = (point - previous).norm();
      const int samples = std::max(1, static_cast<int>(std::ceil(length / (resolution_ * 0.5))));
      bool occupied = false;
      for (int j = 0; j <= samples; ++j) {
        const Eigen::Vector2d probe =
            previous + (point - previous) * (static_cast<double>(j) / samples);
        if (planner_.occupied(probe.x(), probe.y())) {
          occupied = true;
          break;
        }
      }
      if (occupied)
        break;
      remaining += length;
      previous = point;
    }
    // Do not announce goal completion at a temporary safe-prefix endpoint.
    if (end <= nearest + 1 || remaining < 0.15)
      return 0;
    return end;
  }

  bool retainSafePrefix(const Eigen::Vector3d &start) {
    Plan retained = last_successful_plan_;
    auto &poses = retained.path.poses;
    std::size_t nearest = 0;
    const auto end = safePrefixEnd(retained, start, &nearest);
    if (end == 0)
      return false;
    if (end != active_prefix_end_) {
      active_prefix_end_ = end;
      poses.resize(end);
      active_plan_ = std::move(retained);
      // Preserve arrival times when shortening an executing curve. Resume
      // the retained prefix at the sample nearest the current body pose.

      auto &remaining = active_plan_.path.poses;
      remaining.erase(remaining.begin(), remaining.begin() + nearest);
      const rclcpp::Time previous_start(remaining.front().header.stamp, get_clock()->get_clock_type());
      const auto epoch = now();
      active_plan_.path.header.stamp = epoch;
      for (auto &pose : remaining) {
        const rclcpp::Time arrival(pose.header.stamp, get_clock()->get_clock_type());
        pose.header.stamp = epoch + (arrival - previous_start);
      }
      plan_pub_->publish(active_plan_);
    }
    needs_replan_ = true;
    state("ACTIVE");
    return true;
  }
  // Measure continuous solver failure in sensor time. Repeated timer ticks on
  // the same cloud do not spend the retry budget.
  double failure_since_ = -1.0;
  double last_failure_stamp_ = -1.0;
  double solver_retry_seconds_ = 0.0;
  bool retryBudgetExhausted() {
    const double stamp = rclcpp::Time(cloud_->header.stamp).seconds();
    if (failure_since_ < 0.0 || stamp < last_failure_stamp_ ||
        stamp - last_failure_stamp_ > cloud_timeout_)
      failure_since_ = stamp;
    last_failure_stamp_ = stamp;
    return stamp - failure_since_ >= solver_retry_seconds_;
  }
  void recordSolverInput(const Eigen::Vector3d &start, const Eigen::Vector3d &start_velocity,
                         const std::vector<Eigen::Vector3d> &reference,
                         const std::vector<ego_planner::ObstacleInfo> &obstacles, bool planned, bool terminal = false) {
    ++planning_attempt_;
    // Opt-in exact solver inputs for source-parity replay. Exponential sampling
    // bounds disk traffic; normal operation performs no file IO.
    if (!debug_input_directory_.empty() && (terminal || (planning_attempt_ & (planning_attempt_ - 1)) == 0)) {
      const auto file = std::filesystem::path(debug_input_directory_) /
                        ("attempt_" + std::to_string(planning_attempt_) + ".txt");
      std::ofstream output(file);
      output << std::setprecision(17) << now().seconds() << '\n'
             << start.transpose() << '\n'
             << start_velocity.transpose() << '\n'
             << reference.size() << '\n';
      for (const auto &point : reference)
        output << point.transpose() << '\n';
      output << obstacles.size() << '\n';
      for (const auto &point : obstacles)
        output << point.x << ' ' << point.y << ' ' << point.z << '\n';
      output << "RESULT " << planned << '\n';
      if (!output)
        RCLCPP_WARN(get_logger(), "Unable to save solver input: %s", file.c_str());
    }
  }

  double horizon_, stopping_distance_;
  double resolution_, vmax_, map_size_, height_, clearance_, ceiling_, cloud_timeout_,
      last_odom_ = 0;
  std::string frame_;
  rclcpp::Publisher<Plan>::SharedPtr plan_pub_;
  rclcpp::Publisher<nav_interfaces::msg::NavStatus>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr cancel_sub_;
  rclcpp::Subscription<nav_interfaces::msg::NavPlanStatus>::SharedPtr completed_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  void state(const std::string &s) {
    nav_interfaces::msg::NavStatus m;
    m.data = s;
    m.task_id = task_.id();
    state_pub_->publish(m);
  }
  void tick() {
    if (!have_goal_ || !have_odom_ || !cloud_)
      return;
    if (now().seconds() - last_odom_ > 0.5 ||
        now().seconds() - rclcpp::Time(cloud_->header.stamp).seconds() > cloud_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Input ages: odom %.3f cloud %.3f",
                           now().seconds() - last_odom_,
                           now().seconds() - rclcpp::Time(cloud_->header.stamp).seconds());
      state("BLOCKED");
      return;
    }
    if (odom_.header.frame_id != frame_ || cloud_->header.frame_id != frame_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
                            "Odometry and cloud must be in configured global_frame");
      state("BLOCKED");
      return;
    }
    auto &p = odom_.pose.pose.position;
    Eigen::Vector3d start(p.x, p.y, 0), goal(goal_.pose.position.x, goal_.pose.position.y, 0);
    if (std::hypot((goal - start).norm(), goal_.pose.position.z - p.z) < 0.15) {
      have_goal_ = false;
      state("TRAJECTORY_FINISHED");
      return;
    }
    auto &q = odom_.pose.pose.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    // The upstream unit-heading derivatives are demo integration values.
    // Odometry twist is in child_frame_id: transform measured velocity to
    // world XY, especially so a stopped robot is not initialized at 1 m/s.
    const auto &velocity = odom_.twist.twist.linear;
    Eigen::Vector3d start_velocity = rotation * Eigen::Vector3d(velocity.x, velocity.y, velocity.z);
    start_velocity.z() = 0.0;
    const Eigen::Vector3d start_acceleration = Eigen::Vector3d::Zero();
    ego_planner::PathPoint pose{};
    // Keep cell centres fixed in the localization frame as the window rolls.
    pose.x = resolution_ * std::round(p.x / resolution_);
    pose.y = resolution_ * std::round(p.y / resolution_);
    planner_.setGridMap(pose);
    planner_.resetMap();
    std::vector<ego_planner::ObstacleInfo> obstacles;
    const double stamp = rclcpp::Time(cloud_->header.stamp).seconds();
    if (stamp < last_observation_)
      observed_cells_.clear();
    if (stamp != last_observation_) {
      try {
        sensor_msgs::PointCloud2ConstIterator<float> x(*cloud_, "x"), y(*cloud_, "y"),
            z(*cloud_, "z");
        for (; x != x.end(); ++x, ++y, ++z) {
          if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z))
            continue;
          // The upstream grid ignores points outside its configured map window.
          // Crop before insertion instead of logging an error for every distant
          // return; occupancy inside the grid is unchanged.
          if (*x < p.x - map_size_ * 0.5 || *x >= p.x + map_size_ * 0.5 ||
              *y < p.y - map_size_ * 0.5 || *y >= p.y + map_size_ * 0.5)
            continue;
          // Upstream trajectory_publisher.cpp supplies only obstacles within
          // a 10 m planar sensing radius. Keep this private EGO-2D input rule;
          // the grid's 50 m allocation is not its observation horizon.
          if (std::hypot(*x - p.x, *y - p.y) >= kObservationRadius)
            continue;
          double above_ground = *z - (p.z - height_);
          if (above_ground > clearance_ && above_ground < ceiling_)
            observed_cells_[{std::lround(*x / resolution_), std::lround(*y / resolution_)}] =
                {{*x, *y, *z}, stamp};
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "Cloud: %s", e.what());
        state("BLOCKED");
        return;
      }
      last_observation_ = stamp;
    }
    // A scan contains only visible surfaces. Keep recent returns across
    // viewpoints within the same freshness limit as the input cloud.
    for (auto it = observed_cells_.begin(); it != observed_cells_.end();) {
      const auto &cell = it->second;
      const auto &point = cell.point;
      const double height = point.z - (p.z - height_);
      if (stamp - cell.stamp > cloud_timeout_ ||
          std::hypot(point.x - p.x, point.y - p.y) >= kObservationRadius) {
        it = observed_cells_.erase(it);
      } else {
        if (height > clearance_ && height < ceiling_)
          obstacles.push_back(point);
        ++it;
      }
    }
    planner_.setObstacles(obstacles);
    // Upstream develop replans on collision, exhausted reference, or a new
    // goal. Republishing a newly fitted spline every timer tick restarts the
    // controller reference and is not equivalent to executing that spline.
    if (!needs_replan_ && !active_plan_.path.poses.empty()) {
      std::size_t nearest = 0;
      const auto end = safePrefixEnd(active_plan_, start, &nearest);
      // Upstream triggers on a short trajectory (ten 0.1 s samples). Use
      // the remaining timed prefix so a long safe plan can keep executing.
      const auto &poses = active_plan_.path.poses;
      const auto clock_type = get_clock()->get_clock_type();
      const auto progress = std::max(now(), rclcpp::Time(poses[nearest].header.stamp, clock_type));
      const double remaining_time = (rclcpp::Time(poses.back().header.stamp, clock_type) - progress).seconds();
      if (end == active_plan_.path.poses.size() && end > nearest + 1 &&
          (remaining_time >= 0.9 || (goal - start).norm() <= 1.0)) {
        state("ACTIVE");
        return;
      }
      // A newly occupied suffix triggers replanning in this cycle. The
      // measured safe prefix remains available if the optimizer fails.
    }
    if (!use_reference_path_ && route_.empty())
      route_ = {start, goal};
    if (route_.size() < 2) {
      state("BLOCKED");
      return;
    }
    auto reference = routeReference(start);
    if (reference.size() < 5) {
      state("BLOCKED");
      return;
    }
    const Eigen::Vector3d target = reference.back();
    if (!use_reference_path_ && !segmentFree(start.head<2>(), target.head<2>())) {
      auto guide = localGuide(start, target);
      if (guide.size() >= 5 && failed_initializations_ == 0)
        reference = std::move(guide);
    }
    if (failed_initializations_ && !use_reference_path_)
      reference = retryReference(start, start_velocity, target);
    if (reference.size() < 5) {
      state("BLOCKED");
      return;
    }
    state("REPLANNING");
    const bool planned =
        planner_.plan(start, start_velocity, start_acceleration, target, reference);
    if (!planned) {
      ++failed_initializations_;
      const bool retained = retainSafePrefix(start);
      const bool terminal = !retained && retryBudgetExhausted();
      recordSolverInput(start, start_velocity, reference, obstacles, false, terminal);
      if (retained) {
        failure_since_ = -1.0;
      } else if (terminal) {
        have_goal_ = false;
        state("FAILED: solver exhausted retries without an executable path");
      } else {
        state("BLOCKED");
      }
      return;
    }

    auto spline = planner_.trajectory();
    Plan out;
    out.task_id = task_.id();
    // Carry spline sample times into NavPlan. Projecting the body onto an
    // untimed curve can pin progress at a millimetre-scale initial cusp.
    // Uniform time dilation satisfies velocity and acceleration bounds
    // without displacing any collision-checked spline point.
    spline.setPhysicalLimits(vmax_, max_acceleration_, 0.0);
    double ratio = 1.0;
    spline.checkFeasibility(ratio);
    const double time_scale = std::max(1.0, ratio);
    out.representation = Plan::PATH;
    out.path.header.frame_id = frame_;
    const auto epoch = now();
    out.path.header.stamp = epoch;
    const double duration = spline.getTimeSum();
    const int intervals = std::max(1, static_cast<int>(std::ceil(duration / 0.05)));
    for (int i = 0; i <= intervals; ++i) {
      const double t = duration * i / intervals;
      auto point = spline.evaluateDeBoorT(t);
      geometry_msgs::msg::PoseStamped ps;
      ps.header = out.path.header;
      ps.header.stamp = epoch + rclcpp::Duration::from_seconds(time_scale * t);
      ps.pose.position.x = point.x();
      ps.pose.position.y = point.y();
      ps.pose.position.z = p.z;
      ps.pose.orientation.w = 1;
      out.path.poses.push_back(ps);
    }
    const auto end = safePrefixEnd(out, start);
    if (end == 0) {
      ++failed_initializations_;
      const bool retained = retainSafePrefix(start);
      const bool terminal = !retained && retryBudgetExhausted();
      recordSolverInput(start, start_velocity, reference, obstacles, true, terminal);
      if (retained) {
        failure_since_ = -1.0;
      } else if (terminal) {
        have_goal_ = false;
        state("FAILED: optimized path has no executable prefix");
      } else {
        state("BLOCKED");
      }
      return;
    }
    failure_since_ = -1.0;
    recordSolverInput(start, start_velocity, reference, obstacles, true);
    failed_initializations_ = 0;
    // The published prefix has already passed collision checking. Keep
    // tracking it until the regular replan or until new observations
    // invalidate it. Retrying immediately on an unpublished suffix
    // restarts the timed trajectory at every timer tick.
    needs_replan_ = false;
    last_successful_plan_ = out;
    out.path.poses.resize(end);
    active_prefix_end_ = end;
    active_plan_ = out;
    plan_pub_->publish(out);
    state("ACTIVE");
  }

public:
  LocalPlanner() : Node("ego_planner_2d_go2") {
    use_reference_path_ = declare_parameter("use_reference_path", false);
    debug_input_directory_ = declare_parameter("debug_input_directory", std::string());
    if (!debug_input_directory_.empty())
      std::filesystem::create_directories(debug_input_directory_);
    frame_ = declare_parameter("global_frame", std::string("map"));
    vmax_ = declare_parameter("max_velocity", 1.5);
    double acc = max_acceleration_ = declare_parameter("max_acceleration", 1.0);
    horizon_ = declare_parameter("planning_horizon", 4.0);
    if (!std::isfinite(horizon_) || horizon_ <= 0.0 || horizon_ > kObservationRadius ||
        !std::isfinite(acc) || acc <= 0.0 || !std::isfinite(vmax_) || vmax_ <= 0.0)
      throw std::invalid_argument("Invalid local horizon or motion limits");
    stopping_distance_ = vmax_ * vmax_ / (2.0 * acc);
    solver_retry_seconds_ = declare_parameter("solver_retry_seconds", 5.0);
    if (!std::isfinite(solver_retry_seconds_) || solver_retry_seconds_ <= 0.0)
      throw std::invalid_argument("solver_retry_seconds must be finite and positive");
    cloud_timeout_ = declare_parameter("cloud_timeout", 1.0);
    map_size_ = declare_parameter("map_size", 50.0);
    height_ = declare_parameter("body_height", 0.3);
    clearance_ = declare_parameter("ground_clearance", 0.12);
    ceiling_ = declare_parameter("obstacle_height", 1.0);
    resolution_ = declare_parameter("resolution", 0.1);
    double inflation = declare_parameter("inflation_radius", 0.5);
    planner_.initParam(vmax_, acc, 4.0);
    planner_.initEsdfMap(map_size_, map_size_, 2, resolution_, Eigen::Vector3d::Zero(), inflation);
    plan_pub_ = create_publisher<Plan>("local_plan", 10);
    state_pub_ = create_publisher<nav_interfaces::msg::NavStatus>("nav/planner_state", 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::SharedPtr m) {
          odom_ = *m;
          have_odom_ = true;
          last_odom_ = rclcpp::Time(m->header.stamp).seconds();
        });
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr m) { cloud_ = m; });
    reference_sub_ = create_subscription<Plan>(
        "global_plan", 10, [this](Plan::ConstSharedPtr msg) {
          if (!use_reference_path_) {
            if (msg->path.poses.size() != 1)
              return;
            if (!task_.accept(msg->task_id))
              return;
            if (msg->path.header.frame_id != frame_) {
              state("FAILED");
              return;
            }
            failure_since_ = -1.0;
            goal_ = msg->path.poses.front();
            active_plan_ = Plan{};
            last_successful_plan_ = Plan{};
            failed_initializations_ = 0;
            route_.clear();
            needs_replan_ = true;
            have_goal_ = true;
            state("PLANNING");
            return;
          }
          if (!task_.accept(msg->task_id))
            return;
          if (msg->path.header.frame_id != frame_ || msg->path.poses.size() < 2)
            return;
          std::vector<Eigen::Vector3d> points;
          for (const auto &pose : msg->path.poses) {
            const auto &p = pose.pose.position;
            Eigen::Vector3d point(p.x, p.y, p.z);
            if (!point.allFinite() ||
                (!pose.header.frame_id.empty() && pose.header.frame_id != frame_))
              return;
            if (points.empty() || (point - points.back()).norm() > 1e-4)
              points.push_back(point);
          }
          if (points.size() < 2)
            return;
          failure_since_ = -1.0;
          failed_initializations_ = 0;
          route_ = std::move(points);
          active_plan_ = Plan{};
          last_successful_plan_ = Plan{};
          goal_ = msg->path.poses.back();
          needs_replan_ = true;
          have_goal_ = true;
          state("PLANNING");
        });
    completed_sub_ = create_subscription<nav_interfaces::msg::NavPlanStatus>(
        "controller/plan_completed", 10,
        [this](nav_interfaces::msg::NavPlanStatus::ConstSharedPtr m) {
          if (have_goal_ && m->completed && m->task_id == task_.id() &&
              m->task_id == active_plan_.task_id && m->header == active_plan_.path.header)
            needs_replan_ = true;
        });
    cancel_sub_ = create_subscription<nav_interfaces::msg::NavStop>(
        "nav/stop", 10, [this](nav_interfaces::msg::NavStop::SharedPtr m) {
          if (m->data && task_.cancel(m->task_id)) {
            have_goal_ = false;
            active_plan_ = Plan{};
            last_successful_plan_ = Plan{};
            needs_replan_ = true;
          }
        });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(0.05),
                                  [this] { tick(); });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlanner>());
  rclcpp::shutdown();
}
