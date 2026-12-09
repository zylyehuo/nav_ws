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
  std::map<std::pair<long, long>, ego_planner::ObstacleInfo> observed_cells_;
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
  std::vector<Eigen::Vector3d> point_guide_;
  bool following_point_guide_ = false;
  double max_acceleration_, horizon_;

  rclcpp::Subscription<Plan>::SharedPtr reference_sub_;

  // Match trajectory_publisher.cpp: discretize the retained route, select
  // its nearest sample, prepend the measured pose, then discretize again.
  // This is planner-private guidance; it does not publish a global_plan.
  // Use the same spacing in both passes; otherwise the first pass preserves
  // shorter segments and the second pass cannot increase their spacing.
  static constexpr double kReferenceSpacing = 0.3;
  static constexpr double kObservationRadius = 10.0;
  // The upstream route publisher stores XY as floats. It counts samples per
  // segment and puts the last sample exactly at the segment endpoint.
  static std::vector<Eigen::Vector3d> sampleInputRoute(const std::vector<Eigen::Vector3d> &path) {
    const Eigen::Vector2f first = path.front().head<2>().cast<float>();
    std::vector<Eigen::Vector3d> samples{{first.x(), first.y(), 0.0}};
    for (std::size_t i = 1; i < path.size(); ++i) {
      const Eigen::Vector2f a = path[i - 1].head<2>().cast<float>();
      const Eigen::Vector2f b = path[i].head<2>().cast<float>();
      const Eigen::Vector2f delta = b - a;
      const double length = delta.cast<double>().norm();
      const int count = static_cast<int>(length / kReferenceSpacing);
      for (int j = 1; j <= count; ++j) {
        const double ratio = j == count ? 1.0 : j * kReferenceSpacing / length;
        const Eigen::Vector2f point = (a.cast<double>() + ratio * delta.cast<double>()).cast<float>();
        samples.emplace_back(point.x(), point.y(), 0.0);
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

  std::vector<Eigen::Vector3d> routeReference(const Eigen::Vector3d &start, bool use_goal_guide = false) {
    std::vector<Eigen::Vector3d> vertices{start};
    if (!use_goal_guide && !use_reference_path_) {
      // A single global waypoint specifies a destination. Connecting back
      // to the launch-to-goal line would introduce a lateral waypoint.
      vertices.push_back(route_.back());
    } else if (!use_goal_guide) {
      auto sampled = sampleInputRoute(route_);
      // Dense framework routes can consist entirely of sub-interval edges.
      if ((sampled.back().head<2>() - route_.back().head<2>()).norm() > 1e-4)
        sampled = discretize(route_);
      const Eigen::Vector2d body = start.head<2>();
      const auto nearest = std::min_element(sampled.begin(), sampled.end(), [&](const auto &a, const auto &b) {
        return (a.template head<2>() - body).squaredNorm() < (b.template head<2>() - body).squaredNorm();
      });
      for (auto it = nearest; it != sampled.end(); ++it)
        vertices.emplace_back(it->x(), it->y(), 0.0);
    } else {
      const Eigen::Vector3d goal(route_.back().x(), route_.back().y(), 0.0);
      // The vehicle demo retains its input route between optimizations. For
      // a single goal, retain the visible guide until it ends or is blocked.
      if (!point_guide_.empty()) {
        auto nearest = std::min_element(point_guide_.begin(), point_guide_.end(),
            [&](const auto &a, const auto &b) { return (a-start).squaredNorm() < (b-start).squaredNorm(); });
        point_guide_.erase(point_guide_.begin(), nearest);
        Eigen::Vector2d previous = start.head<2>();
        for (const auto &p : point_guide_) {
          if (!planner_.segmentFree(previous, p.head<2>())) {
            point_guide_.clear();
            break;
          }
          previous = p.head<2>();
        }
      }
      if (point_guide_.empty() ||
          ((point_guide_.back()-start).norm() < horizon_ && (point_guide_.back()-goal).norm() > resolution_)) {
        point_guide_.clear();
        const auto line = discretize({start, goal});
        const auto end = std::find_if(line.rbegin(), line.rend(), [&](const Eigen::Vector3d &p) {
          return (p-start).norm() < kObservationRadius - 2*resolution_ && !planner_.occupied(p.x(),p.y());
        });
        if (end != line.rend()) {
          if (!planner_.segmentFree(start.head<2>(), end->head<2>())) {
            auto cells = planner_.searchGuide(start.head<2>(), end->head<2>(), resolution_);
            if (!cells.empty()) {
              cells.push_back(end->head<2>());
              Eigen::Vector2d anchor = start.head<2>();
              for (std::size_t i = 0; i < cells.size(); ++i) {
                if (!planner_.segmentFree(anchor, cells[i]))
                  break;
                while (i + 1 < cells.size() && planner_.segmentFree(anchor, cells[i + 1]))
                  ++i;
                anchor = cells[i];
                point_guide_.emplace_back(anchor.x(), anchor.y(), 0.0);
              }
              if (!point_guide_.empty()) {
                point_guide_.insert(point_guide_.begin(), start);
                point_guide_ = discretize(point_guide_);
              }
            }
          } else {
            point_guide_ = discretize({start, *end});
          }
        }
      }
      if (!point_guide_.empty())
        vertices.insert(vertices.end(), point_guide_.begin(), point_guide_.end());
      else
        vertices.push_back(goal);
    }
    auto reference = use_goal_guide ? discretize(vertices) : sampleInputRoute(vertices);
    if (reference.size() < 2)
      reference = discretize(vertices);
    if (!use_reference_path_) {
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
      if (!planner_.segmentFree(previous, point))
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
    // limits repeated failures; retain every solution to diagnose plan handovers.
    if (!debug_input_directory_.empty() && (planned || terminal || (planning_attempt_ & (planning_attempt_ - 1)) == 0)) {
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
    // Upstream centres the rolling grid on the current vehicle pose.
    pose.x = p.x;
    pose.y = p.y;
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
                {*x, *y, *z};
        }
      } catch (const std::exception &e) {
        RCLCPP_ERROR(get_logger(), "Cloud: %s", e.what());
        state("BLOCKED");
        return;
      }
      last_observation_ = stamp;
    }
    // Like the upstream static obstacle list, keep observed cells inside the
    // rolling window when a pillar occludes them. Cloud freshness is checked
    // separately before planning.
    for (auto it = observed_cells_.begin(); it != observed_cells_.end();) {
      const auto &point = it->second;
      const double height = point.z - (p.z - height_);
      if (std::hypot(point.x - p.x, point.y - p.y) >= kObservationRadius) {
        it = observed_cells_.erase(it);
      } else {
        if (height > clearance_ && height < ceiling_)
          obstacles.push_back(point);
        ++it;
      }
    }
    planner_.setObstacles(obstacles);
    // Check the measured braking distance as well as the reference path:
    // the base can still be moving toward a pillar while the spline turns.
    const Eigen::Vector2d velocity_xy = start_velocity.head<2>();
    const Eigen::Vector2d stop = start.head<2>() +
        velocity_xy * (velocity_xy.norm() / (2.0 * max_acceleration_));
    if (!planner_.occupied(start.x(), start.y()) && !planner_.segmentFree(start.head<2>(), stop)) {
      active_plan_ = Plan{};
      last_successful_plan_ = Plan{};
      needs_replan_ = true;
      state("BLOCKED");
      return;
    }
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
      const auto progress = rclcpp::Time(poses[nearest].header.stamp, clock_type);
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
    // Keep following an accepted detour until the robot reaches its end.
    // Returning to the original line mid-detour can alternate sides on
    // successive replans, even while the same obstacle is still visible.
    bool use_guide = following_point_guide_ && !use_reference_path_ &&
        !point_guide_.empty() && (point_guide_.back() - start).norm() > horizon_;
    auto reference = routeReference(start, use_guide);
    if (reference.size() < 5) {
      state("BLOCKED");
      return;
    }
    state("REPLANNING");
    Plan out;
    std::size_t end = 0;
    auto solve = [&]() {
      if (!planner_.plan(start, start_velocity, start_acceleration, reference.back(), reference))
        return false;
      out = sampleSolution(p.z);
      alignPlanStart(out, start);
      end = safePrefixEnd(out, start);
      return true;
    };
    bool planned = solve();
    if (!use_reference_path_ && (end == 0 || end < out.path.poses.size())) {
      auto alternate = routeReference(start, !use_guide);
      if (alternate.size() >= 5 && alternate != reference) {
        recordSolverInput(start, start_velocity, reference, obstacles, planned);
        auto first_reference = std::move(reference);
        auto first_plan = std::move(out);
        const auto first_end = end;
        const bool first_solved = planned;
        reference = std::move(alternate);
        end = 0;
        planned = solve();
        if (first_end == 0 || (end > 0 && end == out.path.poses.size())) {
          use_guide = !use_guide;
        } else {
          recordSolverInput(start, start_velocity, reference, obstacles, planned);
          reference = std::move(first_reference);
          out = std::move(first_plan);
          end = first_end;
          planned = first_solved;
        }
      }
    }
    if (end == 0) {
      const bool retained = retainSafePrefix(start);
      const bool terminal = !retained && retryBudgetExhausted();
      recordSolverInput(start, start_velocity, reference, obstacles, planned, terminal);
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
    following_point_guide_ = use_guide;
    recordSolverInput(start, start_velocity, reference, obstacles, true);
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
      throw std::invalid_argument("Invalid motion limits");
    solver_retry_seconds_ = declare_parameter("solver_retry_seconds", 5.0);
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
            route_.clear();
            point_guide_.clear();
            following_point_guide_ = false;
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
