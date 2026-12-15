#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <rclcpp/create_timer.hpp>
#include <std_msgs/msg/header.hpp>
// Nav interface integration. Copyright (c) 2026 Yiliang Zhou.
#include <Eigen/Geometry>
#include <algorithm>
#include <map>
#include <optional>
#include "ground_projection.hpp"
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
  // Keep all returns from the latest scan of a world cell. The vehicle
  // grid moves with the measured pose, so even two points in the same
  // world cell can occupy different cells of the planner grid.
  struct ObservedCell {
    std::vector<ego_planner::ObstacleInfo> returns;
    double stamp = -1.0;
    void add(const ego_planner::ObstacleInfo &point, double time) {
      if (stamp != time) {
        returns.clear();
        stamp = time;
      }
      returns.push_back(point);
    }
  };
  std::map<std::pair<long, long>, ObservedCell> observed_cells_;
  double last_observation_ = -1.0;
  bool have_odom_ = false, have_goal_ = false;
  Plan active_plan_;
  std::vector<Eigen::Vector2f> collision_samples_;
  Plan last_successful_plan_;
  Plan standby_plan_;
  std::size_t active_prefix_end_ = 0;
  bool controller_completed_ = false;
  bool use_reference_path_ = false;
  bool terrain_projection_ = false;
  std::string debug_input_directory_;
  bool debug_all_attempts_ = false;
  std::size_t planning_attempt_ = 0;
  std::vector<Eigen::Vector3d> route_;
  double max_acceleration_, horizon_;

  rclcpp::Subscription<Plan>::SharedPtr reference_sub_;

  // Match trajectory_publisher.cpp: discretize the retained route, select
  // its nearest sample, prepend the measured pose, then discretize again.
  // This is planner-private guidance; it does not publish a global_plan.
  // Use the same spacing in both passes; otherwise the first pass preserves
  // shorter segments and the second pass cannot increase their spacing.
  static constexpr double kReferenceSpacing = 0.3;
  static constexpr double kPlanningPeriod = 0.05;
  static constexpr double kObservationRadius = 10.0;
  static constexpr double kGoalTolerance = 0.15;
  // The upstream route publisher stores XY as floats. It counts samples per
  // segment and puts the last sample exactly at the segment endpoint.
  static std::vector<Eigen::Vector3d> sampleInputRoute(const std::vector<Eigen::Vector3d> &path) {
    const Eigen::Vector2f first = path.front().head<2>().cast<float>();
    std::vector<Eigen::Vector3d> samples{{first.x(), first.y(), path.front().z()}};
    for (std::size_t i = 1; i < path.size(); ++i) {
      const Eigen::Vector2f a = path[i - 1].head<2>().cast<float>();
      const Eigen::Vector2f b = path[i].head<2>().cast<float>();
      const Eigen::Vector2f delta = b - a;
      const double length = delta.cast<double>().norm();
      const int count = static_cast<int>(length / kReferenceSpacing);
      for (int j = 1; j <= count; ++j) {
        const double ratio = j == count ? 1.0 : j * kReferenceSpacing / length;
        const Eigen::Vector2f point = (a.cast<double>() + ratio * delta.cast<double>()).cast<float>();
        samples.emplace_back(point.x(), point.y(),
                             path[i - 1].z() + ratio * (path[i].z() - path[i - 1].z()));
      }
    }
    return samples;
  }

  static std::vector<Eigen::Vector3d> discretize(const std::vector<Eigen::Vector3d> &path) {
    if (path.empty())
      return {};
    std::vector<Eigen::Vector3d> result{path.front()};
    double next = kReferenceSpacing;
    for (std::size_t i = 1; i < path.size(); ++i) {
      const Eigen::Vector3d delta = path[i] - path[i - 1];
      const double length = delta.norm();
      if (length < 1e-9)
        continue;
      while (next <= length) {
        result.push_back(path[i - 1] + (next / length) * delta);
        next += kReferenceSpacing;
      }
      next -= length;
    }
    if ((result.back() - path.back()).norm() > 1e-6)
      result.push_back(path.back());
    return result;
  }

  std::vector<Eigen::Vector3d> routeReference(const Eigen::Vector3d &start) {
    const auto &input = route_;
    auto sampled = sampleInputRoute(input);
    // Dense framework routes may contain only sub-interval edges.
    if (use_reference_path_ && (sampled.back().head<2>() - input.back().head<2>()).norm() > 1e-4)
      sampled = discretize(input);
    const Eigen::Vector2d body = start.head<2>().cast<float>().cast<double>();
    // Disambiguate overlapping storeys before handing the route to the
    // planar vehicle interface. Keep the vehicle's XY sampling unchanged.
    const bool match_height = terrain_projection_ && use_reference_path_;
    const auto distance = [&](const Eigen::Vector3d &point) {
      const double dz = match_height ? point.z() - odom_.pose.pose.position.z : 0.0;
      return (point.head<2>() - body).squaredNorm() + dz * dz;
    };
    const auto nearest = std::min_element(sampled.begin(), sampled.end(),
        [&](const auto &a, const auto &b) { return distance(a) < distance(b); });
    std::vector<Eigen::Vector3d> vertices{start};
    vertices.insert(vertices.end(), nearest, sampled.end());
    for (auto &point : vertices)
      point.z() = 0.;
    auto reference = sampleInputRoute(vertices);
    // The two sampling passes can discard every short terminal edge.
    // Preserve the endpoint and enough fitting points for a cubic spline.
    if (reference.size() < 5) {
      if (!use_reference_path_)
        vertices = {start, input.back()};
      reference = discretize(vertices);
    }
    if (!use_reference_path_ && horizon_ > 0.0) {
      double length = 0.0;
      for (std::size_t i = 1; i < reference.size(); ++i) {
        length += (reference[i] - reference[i - 1]).norm();
        if (length > horizon_ && i >= 2) {
          reference.resize(i);
          break;
        }
      }
    }
    if (reference.size() > 50)
      reference.resize(50);
    while (reference.size() >= 2 && reference.size() < 5) {
      std::size_t longest = 1;
      for (std::size_t i = 2; i < reference.size(); ++i) {
        if ((reference[i] - reference[i - 1]).squaredNorm() >
            (reference[longest] - reference[longest - 1]).squaredNorm())
          longest = i;
      }
      const Eigen::Vector3d middle = (reference[longest - 1] + reference[longest]) * 0.5;
      reference.insert(reference.begin() + longest, middle);
    }
    return reference;
  }
  Plan sampleSolution(double height) {
    auto spline = planner_.trajectory();
    Plan out;
    out.task_id = task_.id();
    // Carry spline sample times into NavPlan. Projecting the body onto an
    // untimed curve can pin progress at a millimetre-scale initial cusp.
    // Uniform time dilation satisfies velocity and acceleration bounds
    // without displacing any collision-checked spline point.
    // The common controller limits planar norms, while EGO tests each axis.
    // Derivative splines stay within the convex hull of their control points.
    auto velocity_spline = spline.getDerivative();
    const auto acceleration = velocity_spline.getDerivative().getControlPoint();
    const double speed_bound = velocity_spline.getControlPoint().topRows(2).colwise().norm().maxCoeff();
    const double acceleration_bound = acceleration.topRows(2).colwise().norm().maxCoeff();
    const double time_scale = std::max({1.0, speed_bound / vmax_,
                                        std::sqrt(acceleration_bound / max_acceleration_)});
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
      ps.pose.position.z = height;
      ps.pose.orientation.w = 1;
      out.path.poses.push_back(ps);
    }
    return out;
  }

  // The upstream vehicle tracker enters a new path at the sample nearest
  // the body. A least-squares spline can begin behind the measured pose.
  // Limit the projection to the initial approach so a later crossing
  // cannot skip a loop. Check the connector on the same inflated map.
  void alignPlanStart(Plan &plan, const Eigen::Vector3d &start) {
    auto &poses = plan.path.poses;
    const Eigen::Vector2d body = start.head<2>();
    auto xy = [](const auto &pose) {
      return Eigen::Vector2d(pose.pose.position.x, pose.pose.position.y);
    };
    std::size_t entry = 0;
    while (entry + 1 < poses.size() &&
           (xy(poses[entry + 1]) - body).squaredNorm() < (xy(poses[entry]) - body).squaredNorm())
      ++entry;
    if (entry == 0 || entry + 1 >= poses.size() || !planner_.segmentFree(body, xy(poses[entry])))
      return;
    poses.erase(poses.begin(), poses.begin() + entry);
    const auto clock_type = get_clock()->get_clock_type();
    const rclcpp::Time first(poses.front().header.stamp, clock_type);
    const rclcpp::Time epoch(plan.path.header.stamp, clock_type);
    for (auto &pose : poses)
      pose.header.stamp = epoch + (rclcpp::Time(pose.header.stamp, clock_type) - first);
  }

  // The upstream least-squares fit has a soft starting position. Blend its
  // execution samples onto the measured centre, leaving the solved spline
  // available for native collision detection and the rest of the path intact.
  void anchorExecutionStart(Plan &plan, const Eigen::Vector3d &start) {
    auto &poses = plan.path.poses;
    if (poses.size() < 2)
      return;
    const auto clock_type = get_clock()->get_clock_type();
    const rclcpp::Time epoch(poses.front().header.stamp, clock_type);
    const auto &first = poses.front().pose.position;
    const Eigen::Vector2d offset(start.x() - first.x, start.y() - first.y);
    const double duration = (rclcpp::Time(poses.back().header.stamp, clock_type) - epoch).seconds();
    if (offset.norm() < 1e-9 || duration <= 0.0)
      return;
    // The cubic blend has zero endpoint slopes and peak acceleration 6d/T².
    const double blend = std::min(duration, std::sqrt(6.0 * offset.norm() / max_acceleration_));
    double scale = 1.0;
    double previous_time = 0.0, previous_dt = 0.0;
    Eigen::Vector2d previous = start.head<2>(), previous_velocity = Eigen::Vector2d::Zero();
    for (auto &pose : poses) {
      const double t = (rclcpp::Time(pose.header.stamp, clock_type) - epoch).seconds();
      auto &p = pose.pose.position;
      if (t < blend) {
        const double u = t / blend;
        const double weight = (1.0 - u) * (1.0 - u) * (1.0 + 2.0 * u);
        p.x += weight * offset.x();
        p.y += weight * offset.y();
      }
      const Eigen::Vector2d point(p.x, p.y);
      const double dt = t - previous_time;
      if (dt > 0.0) {
        const Eigen::Vector2d velocity = (point - previous) / dt;
        scale = std::max(scale, velocity.norm() / vmax_);
        if (previous_dt > 0.0) {
          const double acceleration = 2.0 * (velocity - previous_velocity).norm() / (dt + previous_dt);
          scale = std::max(scale, std::sqrt(acceleration / max_acceleration_));
        }
        previous_velocity = velocity;
      }
      previous = point;
      previous_time = t;
      previous_dt = dt;
    }
    if (scale > 1.0)
      for (auto &pose : poses) {
        const auto dt = rclcpp::Time(pose.header.stamp, clock_type) - epoch;
        pose.header.stamp = epoch + rclcpp::Duration::from_seconds(scale * dt.seconds());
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
    // A new timed plan executes from sample zero. Only an already executing
    // plan can skip samples behind the robot.
    if (nearest_index) {
      for (std::size_t i = 1; i < poses.size(); ++i)
        if ((xy(poses[i]) - start.head<2>()).squaredNorm() <
            (xy(poses[nearest]) - start.head<2>()).squaredNorm())
          nearest = i;
      *nearest_index = nearest;
    }
    Eigen::Vector2d previous = start.head<2>();
    std::size_t end = nearest;
    double remaining = 0.0;
    for (; end < poses.size(); ++end) {
      const Eigen::Vector2d point = xy(poses[end]);
      const double length = (point - previous).norm();
      // The native solver can fit beyond the 10 m observation window. Keep
      // those points for upstream replanning, outside the controller prefix.
      if ((point - start.head<2>()).squaredNorm() >= kObservationRadius * kObservationRadius ||
          !planner_.segmentFree(previous, point))
        break;
      remaining += length;
      previous = point;
    }
    // Do not announce goal completion at a temporary safe-prefix endpoint.
    const auto &last = poses.back().pose.position;
    const auto &goal = goal_.pose.position;
    const bool reaches_goal = end == poses.size() &&
        std::hypot(last.x - goal.x, last.y - goal.y) < kGoalTolerance;
    if (end <= nearest + 1 || (remaining < kGoalTolerance && !reaches_goal))
      return 0;
    return end;
  }

  // Only the current map, actual progress and the controller's matching
  // completion message can release the executing path on this task.
  enum class Execution { empty, following, obstructed, exhausted };
  Execution executionState(const Eigen::Vector3d &start) {
    const auto &poses = active_plan_.path.poses;
    if (poses.empty())
      return Execution::empty;
    if (controller_completed_)
      return Execution::exhausted;
    std::size_t nearest = 0;
    const auto end = safePrefixEnd(active_plan_, start, &nearest);
    if (end == poses.size())
      return Execution::following;
    const auto &last = poses.back().pose.position;
    if (end == 0 && (nearest + 1 == poses.size() ||
        std::hypot(last.x - start.x(), last.y - start.y()) < kGoalTolerance))
      return Execution::exhausted;
    return Execution::obstructed;
  }

  // Use the latest successful source fit when it can be joined on the new
  // map. Its original clock and its original collision check have expired.
  bool resumePlan(const Plan &saved, const Eigen::Vector3d &start, Execution execution,
                  bool is_active_source) {
    const auto &points = saved.path.poses;
    if (points.size() < 2 || saved.task_id != task_.id())
      return false;
    const auto distance = [&](const auto &pose) {
      const auto &p = pose.pose.position;
      return std::hypot(p.x - start.x(), p.y - start.y());
    };
    const auto it = std::min_element(points.begin(), points.end(), [&](const auto &a, const auto &b) {
      return distance(a) < distance(b);
    });
    const auto nearest = static_cast<std::size_t>(it - points.begin());
    // The upstream vehicle tracker looks ahead one metre. Only rejoin a
    // nearby curve over a free connector, then check the whole new prefix.
    if (nearest + 1 >= points.size() || distance(*it) > 1.0 ||
        !planner_.segmentFree(start.head<2>(), {it->pose.position.x, it->pose.position.y}))
      return false;
    Plan retained = saved;
    auto &poses = retained.path.poses;
    poses.erase(poses.begin(), poses.begin() + nearest);
    const auto clock_type = get_clock()->get_clock_type();
    const rclcpp::Time previous_start(poses.front().header.stamp, clock_type);
    const auto epoch = now();
    retained.path.header.stamp = epoch;
    for (auto &pose : poses) {
      const rclcpp::Time arrival(pose.header.stamp, clock_type);
      pose.header.stamp = epoch + (arrival - previous_start);
    }
    const auto end = safePrefixEnd(retained, start);
    if (end == 0 || (is_active_source && execution == Execution::exhausted &&
                     nearest + end <= active_prefix_end_))
      return false;
    if (!debug_input_directory_.empty())
      RCLCPP_INFO(get_logger(), "resumed path: from=%.9f source=%s nearest=%zu",
                  rclcpp::Time(saved.path.header.stamp, clock_type).seconds(),
                  is_active_source ? "active" : "standby", nearest);
    publishPrefix(std::move(retained), end);
    return true;
  }

  void publishPrefix(Plan plan, std::size_t end) {
    last_successful_plan_ = plan;
    plan.path.poses.resize(end);
    active_prefix_end_ = end;
    active_plan_ = std::move(plan);
    controller_completed_ = false;
    plan_pub_->publish(active_plan_);
    state("ACTIVE");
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
  void recordSolverInput(float yaw, const Eigen::Vector3d &start, const Eigen::Vector3d &start_velocity,
                         const std::vector<Eigen::Vector3d> &reference,
                         const std::vector<ego_planner::ObstacleInfo> &obstacles, bool planned, bool force_snapshot = false) {
    ++planning_attempt_;
    // Opt-in exact solver inputs for source-parity replay. Exponential sampling
    // limits repeated failures; retain every solution and handover to diagnose execution.
    if (!debug_input_directory_.empty() &&
        (debug_all_attempts_ || planned || force_snapshot || (planning_attempt_ & (planning_attempt_ - 1)) == 0)) {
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
      output << "YAW " << yaw << '\n';
      output << "RESULT " << planned << '\n';
      if (!output)
        RCLCPP_WARN(get_logger(), "Unable to save solver input: %s", file.c_str());
    }
  }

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
    if (std::hypot((goal - start).norm(), goal_.pose.position.z - p.z) < kGoalTolerance) {
      have_goal_ = false;
      state("TRAJECTORY_FINISHED");
      return;
    }
    auto &q = odom_.pose.pose.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    // JackJu PlannerInterface::makePlan uses the vehicle heading as
    // both initial derivatives. Braking still uses observed world velocity.
    const auto &velocity = odom_.twist.twist.linear;
    const Eigen::Vector3d measured = rotation * Eigen::Vector3d(velocity.x, velocity.y, velocity.z);
    const Eigen::Vector3d forward = rotation * Eigen::Vector3d::UnitX();
    const float yaw = static_cast<float>(std::atan2(forward.y(), forward.x()));
    const Eigen::Vector3d start_velocity(std::cos(yaw), std::sin(yaw), 0.0);
    const Eigen::Vector3d start_acceleration = start_velocity;
    ego_planner::PathPoint pose{};
    // Upstream centres the rolling grid on the current vehicle pose.
    pose.x = p.x;
    pose.y = p.y;
    pose.z = yaw;
    planner_.setGridMap(pose);
    planner_.resetMap();
    std::vector<ego_planner::ObstacleInfo> obstacles;
    const double stamp = rclcpp::Time(cloud_->header.stamp).seconds();
    if (stamp < last_observation_)
      observed_cells_.clear();
    if (stamp != last_observation_) {
      std::optional<ego_go2::GroundProjection> surface;
      std::vector<ego_planner::ObstacleInfo> returns;
      if (terrain_projection_) {
        surface.emplace(p.x, p.y, p.z - height_);
        returns.reserve(cloud_->width * cloud_->height);
      }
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
          if (surface) {
            returns.push_back({*x, *y, *z});
            surface->add(returns.back());
            continue;
          }
          double above_ground = *z - (p.z - height_);
          if (above_ground > clearance_ && above_ground < ceiling_)
            observed_cells_[{std::lround(*x / resolution_), std::lround(*y / resolution_)}]
                .add({*x, *y, *z}, stamp);
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "Cloud: %s", e.what());
        state("BLOCKED");
        return;
      }
      if (surface) {
        // Rebuild from this scan only. A retained XY cell from a different
        // storey must never become an obstacle on the current surface.
        surface->connect();
        observed_cells_.clear();
        auto insert = [&](const ego_planner::ObstacleInfo &point) {
          observed_cells_[{std::lround(point.x / resolution_),
                           std::lround(point.y / resolution_)}].add(point, stamp);
        };
        for (const auto &point : returns)
          if (surface->obstacle(point, clearance_, ceiling_))
            insert(point);
        std::vector<ego_planner::ObstacleInfo> edges;
        surface->edges(edges);
        for (const auto &point : edges)
          insert(point);
      }
      last_observation_ = stamp;
    }
    // Like the upstream static obstacle list, keep observed cells inside the
    // rolling window when a pillar occludes them. Cloud freshness is checked
    // separately before planning.
    for (auto it = observed_cells_.begin(); it != observed_cells_.end();) {
      auto &returns = it->second.returns;
      returns.erase(std::remove_if(returns.begin(), returns.end(), [&](const auto &point) {
        return std::hypot(point.x - p.x, point.y - p.y) >= kObservationRadius;
      }), returns.end());
      if (returns.empty()) {
        it = observed_cells_.erase(it);
        continue;
      }
      for (const auto &point : returns) {
        const double height = point.z - (p.z - height_);
        if (terrain_projection_ || (height > clearance_ && height < ceiling_))
          obstacles.push_back(point);
      }
      ++it;
    }
    std::sort(obstacles.begin(), obstacles.end(), [](const auto &a, const auto &b) { return a.x < b.x; });
    planner_.setObstacles(obstacles);
    // Check the measured braking distance as well as the reference path:
    // the base can still be moving toward a pillar while the spline turns.
    const Eigen::Vector2d velocity_xy = measured.head<2>();
    const Eigen::Vector2d stop = start.head<2>() +
        velocity_xy * (std::max(0.0, now().seconds() - last_odom_) + kPlanningPeriod +
                       velocity_xy.norm() / (2.0 * max_acceleration_));
    if (!planner_.occupied(start.x(), start.y()) && !planner_.segmentFree(start.head<2>(), stop)) {
      // BLOCKED freezes the PID clock. Recheck the retained path as soon as
      // braking clears so a transient stop does not replace a valid route.
      state("BLOCKED");
      return;
    }
    const auto execution = executionState(start);
    // Upstream checks its last solved spline in full, including the part
    // beyond the executable prefix. A new fit does not revoke permission
    // to finish the current collision-checked Go2 path.
    const bool following = execution == Execution::following;
    if (following)
      failure_since_ = -1.0;
    const auto collision_free = [&] {
      return collision_samples_.size() >= 10 &&
             std::none_of(collision_samples_.begin(), collision_samples_.end(), [&](const auto &point) {
               return planner_.occupied(point.x(), point.y());
             });
    };
    if (following && collision_free()) {
      state("ACTIVE");
      return;
    }
    if (!use_reference_path_) {
      // A single goal carries no persistent route to rejoin after a detour.
      route_.clear();
      // Provide the vehicle demo with collinear input vertices as in the
      // framework's straight fixed route. No obstacle information enters
      // this conversion. Both upstream sampling passes still run unchanged.
      const int count = std::max(1, static_cast<int>(std::round((goal - start).norm() / 0.5)));
      for (int i = 0; i < count; ++i)
        route_.push_back(start + (goal - start) * (static_cast<double>(i) / count));
      route_.push_back(goal);
    }
    if (route_.size() < 2) {
      state("BLOCKED");
      return;
    }
    auto reference = routeReference(start);
    if (execution == Execution::obstructed)
      state("BLOCKED");
    Plan out;
    std::size_t end = 0;
    // The vehicle interface stores PathPoint in floats, fits the waypoints
    // at z=0.2 and drops that row before optimizing XY. The goal has z=0.
    const Eigen::Vector3d solver_start(pose.x, pose.y, 0.0);
    for (auto &point : reference) {
      point.x() = static_cast<float>(point.x());
      point.y() = static_cast<float>(point.y());
      point.z() = 0.2;
    }
    // parameterizeToBspline needs at least four input points.
    const bool planned = reference.size() >= 4 &&
        planner_.plan(solver_start, start_velocity, start_acceleration,
                      Eigen::Vector3d(reference.back().x(), reference.back().y(), 0.), reference);
    if (planned) {
      auto spline = planner_.trajectory();
      const double duration = spline.getTimeSum();
      collision_samples_.clear();
      for (double t = 0.0; t <= duration; t += 0.1)
        collision_samples_.push_back(spline.evaluateDeBoorT(t).head<2>().cast<float>());
    }
    if (!debug_input_directory_.empty()) {
      const char *reason = following ? "following" : execution == Execution::empty ? "empty" :
                           execution == Execution::exhausted ? "exhausted" : "obstructed";
      RCLCPP_INFO(get_logger(), "execution check: attempt=%zu path=%s solved=%d",
                  planning_attempt_ + 1, reason, planned);
    }
    if (planned) {
      out = sampleSolution(p.z);
      alignPlanStart(out, start);
      anchorExecutionStart(out, start);
    }
    if (planned)
      end = safePrefixEnd(out, start);
    // Only a clear replacement suppresses further upstream replanning.
    // Activate it before the next collision check can skip this tick.
    // A partially blocked fit can still provide a standby prefix.
    if (following && (!planned || end == 0 || !collision_free())) {
      if (planned)
        standby_plan_ = std::move(out);
      recordSolverInput(yaw, solver_start, start_velocity, reference, obstacles, planned);
      state("ACTIVE");
      return;
    }
    if (end == 0) {
      const bool used_standby = resumePlan(standby_plan_, start, execution, false);
      const bool retained = used_standby || resumePlan(last_successful_plan_, start, execution, true);
      if (used_standby)
        standby_plan_ = Plan{};
      if (planned)
        standby_plan_ = std::move(out);
      const bool terminal = !retained && retryBudgetExhausted();
      recordSolverInput(yaw, solver_start, start_velocity, reference, obstacles, planned, retained || terminal);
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
    failure_since_ = -1.0;
    recordSolverInput(yaw, solver_start, start_velocity, reference, obstacles, true);
    standby_plan_ = Plan{};
    publishPrefix(std::move(out), end);
  }

public:
  LocalPlanner() : Node("ego_planner_2d_go2") {
    terrain_projection_ = declare_parameter("terrain_projection", false);
    use_reference_path_ = declare_parameter("use_reference_path", false);
    debug_input_directory_ = declare_parameter("debug_input_directory", std::string());
    debug_all_attempts_ = declare_parameter("debug_all_attempts", false);
    if (!debug_input_directory_.empty())
      std::filesystem::create_directories(debug_input_directory_);
    frame_ = declare_parameter("global_frame", std::string("map"));
    vmax_ = declare_parameter("max_velocity", 1.5);
    double acc = max_acceleration_ = declare_parameter("max_acceleration", 1.0);
    horizon_ = declare_parameter("planning_horizon", 0.0);
    if (!std::isfinite(horizon_) || horizon_ < 0.0 || horizon_ > kObservationRadius ||
        !std::isfinite(acc) || acc <= 0.0 || !std::isfinite(vmax_) || vmax_ <= 0.0)
      throw std::invalid_argument("Invalid motion limits");
    solver_retry_seconds_ = declare_parameter("solver_retry_seconds", 2.0);
    if (!std::isfinite(solver_retry_seconds_) || solver_retry_seconds_ <= 0.0)
      throw std::invalid_argument("solver_retry_seconds must be finite and positive");
    cloud_timeout_ = declare_parameter("cloud_timeout", 1.0);
    map_size_ = declare_parameter("map_size", 50.0);
    height_ = declare_parameter("body_height", 0.3);
    clearance_ = declare_parameter("ground_clearance", 0.12);
    ceiling_ = declare_parameter("obstacle_height", 1.0);
    resolution_ = declare_parameter("resolution", 0.1);
    double inflation = declare_parameter("inflation_radius", 0.3);
    planner_.initParam(vmax_, acc, 4.0);
    if (!std::isfinite(resolution_) || resolution_ <= 0.0 || !std::isfinite(inflation) || inflation <= 0.0)
      throw std::invalid_argument("Invalid EGO-2D grid resolution or inflation radius");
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
            standby_plan_ = Plan{};
            route_.clear();
            controller_completed_ = false;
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
          route_ = std::move(points);
          active_plan_ = Plan{};
          last_successful_plan_ = Plan{};
          standby_plan_ = Plan{};
          goal_ = msg->path.poses.back();
          controller_completed_ = false;
          have_goal_ = true;
          state("PLANNING");
        });
    completed_sub_ = create_subscription<nav_interfaces::msg::NavPlanStatus>(
        "controller/plan_completed", 10,
        [this](nav_interfaces::msg::NavPlanStatus::ConstSharedPtr m) {
          if (have_goal_ && m->completed && m->task_id == task_.id() &&
              m->task_id == active_plan_.task_id && m->header == active_plan_.path.header)
            controller_completed_ = true;
        });
    cancel_sub_ = create_subscription<nav_interfaces::msg::NavStop>(
        "nav/stop", 10, [this](nav_interfaces::msg::NavStop::SharedPtr m) {
          if (m->data && task_.cancel(m->task_id)) {
            have_goal_ = false;
            active_plan_ = Plan{};
            last_successful_plan_ = Plan{};
            standby_plan_ = Plan{};
            controller_completed_ = false;
          }
        });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(kPlanningPeriod),
                                  [this] { tick(); });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalPlanner>());
  rclcpp::shutdown();
}
