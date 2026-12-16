#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <rclcpp/create_timer.hpp>
#include <art_planner_go2/srv/cost_query.hpp>
#include <art_planner/planners/prm_motion_cost.h>
#include <art_planner/planners/lazy_prm_star_min_update.h>
#include <art_planner/objectives/motion_cost_objective.h>
#include <nav_trajectory/reference_route.hpp>
// Nav interface integration. Copyright (c) 2026 Yiliang Zhou.
#include <Eigen/Geometry>
#include <algorithm>
#include <atomic>
#include <deque>
#include <limits>
#include <mutex>
#include <optional>
#include <art_planner/planner.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/string.hpp>
using Plan = nav_interfaces::msg::NavPlan;
constexpr double braking_check_period = 0.05;
// As in upstream PlannerRos, expose the processed map for inspection without
// changing the planner's map processing or collision checks.
class ArtPlanner : public art_planner::Planner {
public:
  using art_planner::Planner::Planner;
  void setMotionCosts(const art_planner::MotionCostObjective::MotionCostFunc &update,
                      const art_planner::MotionCostObjective::MotionCostFunc &cached) {
    using namespace art_planner;
    ss_->getPlanner()->as<PRMMotionCost>()->setMaintainer(std::make_unique<PRMMotionCostMaintainer>(
        map_, params_, std::make_unique<MotionCostObjective::MotionCostFunc>(update)));
    ss_->setOptimizationObjective(std::make_shared<MotionCostObjective>(
        ss_->getSpaceInformation(), params_,
        std::make_unique<MotionCostObjective::MotionCostFunc>(cached)));
  }
  void boundQueryGoal(ob::State *goal) const {
    // ART solves in the rolling grid. Use the bounds set from its current
    // cell centers for both the native query and the recorded query pose.
    if (!space_->satisfiesBounds(goal))
      space_->enforceBounds(goal);
  }
  Eigen::Vector3d localGoal(const Eigen::Vector3d &base, const Eigen::Vector3d &goal) const {
    std::lock_guard<std::mutex> lock(map_mutex_);
    const auto &grid = map_->getMap();
    // Clip along the original ray. A centre on the last grid cell puts
    // the leading feet outside the terrain available to the solver.
    const auto &robot = params_->robot;
    const double margin = std::max(
        0.5 * std::hypot(robot.torso.length, robot.torso.width),
        std::hypot(robot.feet.offset.x, robot.feet.offset.y) +
            params_->planner.safety.foothold_margin);
    const Eigen::Vector2d half =
        (0.5 * (grid.getLength() - grid.getResolution()) - margin).max(0.).matrix();
    const Eigen::Vector2d from = base.head<2>() - grid.getPosition();
    const Eigen::Vector3d delta = goal - base;
    double fraction = 1.;
    for (int i = 0; i < 2; ++i) {
      if (std::abs(delta[i]) > 1e-9) {
        const double limit = std::copysign(half[i], delta[i]);
        fraction = std::min(fraction, (limit - from[i]) / delta[i]);
      }
    }
    return base + std::max(0., fraction) * delta;
  }
  void prepareCurrentQuery() {
    // Match upstream PlannerRos::updateMapAndPlanFromCurrentRobotPose.
    // LazyPRMStarMinUpdate::clear keeps its roadmap but clears the old query.
    ss_->clear();
    ss_->setup();
    // OMPL defaults to 1% of the entire state extent (about 8.5 cm
    // in our rolling grid). That can skip a torso contact within one
    // cell. Sample at least twice across the half-cell Go2 allowance.
    const double max_step = map_->getMap().getResolution() * 0.25;
    for (unsigned int i = 0; i < space_->getSubspaceCount(); ++i) {
      const auto &part = space_->getSubspace(i);
      const double interval = part->getLongestValidSegmentLength();
      part->setValidSegmentCountFactor(
          std::max(1u, static_cast<unsigned int>(std::ceil(interval / max_step))));
    }
    if (params_->planner.name == "prm_motion_cost")
      ss_->getPlanner()->as<art_planner::PRMMotionCost>()->sampleGraph();
  }
  // clearQuery() preserves the graph, including rejected segments.
  // Keep the graph while following a valid path. With no path left,
  // a cold query can also recover from repeated roadmap timeouts.
  void recheckRejectedEdges(bool can_continue) {
    if (params_->planner.name != "lazy_prm_star_min_update")
      return;
    auto *roadmap = ss_->getPlanner()->as<art_planner::LazyPRMStarMinUpdate>();
    if (can_continue)
      roadmap->clearValidity();
    else
      roadmap->og::LazyPRM::clear();
  }
  art_planner::PlannerStatus planCurrent(const ob::ScopedState<> &start,
                                         const ob::ScopedState<> &goal) {
    return plan(start, goal);
  }
  grid_map::GridMap processedMap() const {
    std::lock_guard<std::mutex> lock(map_mutex_);
    return map_->getMap();
  }
  // Go2 execution guard only. Do not alter native sampling, start
  // recovery or the vertices that ART returns to the adapter.
  bool clearsMeasuredColumns(const ob::State *state) const {
    using namespace art_planner;
    const Pose3 pose = Pose3FromSE3(state) * Pose3FromXYZ(params_->robot.torso.offset.x,
        params_->robot.torso.offset.y, params_->robot.torso.offset.z - params_->robot.feet.offset.z);
    // ODE can miss a heightfield ridge between the box corners. A column
    // of measured terrain entering the box is already sufficient evidence
    // of contact. Keep the ODE triangle test for all remaining cases.
    // Basic converted the grid to default start index before setHeightField.
    const auto& grid = map_->getMap();
    const auto& heights = grid.get(params_->planner.elevation_layer);
    const auto& torso = params_->robot.torso;
    const Eigen::Vector3f half(torso.length * 0.5, torso.width * 0.5, torso.height * 0.5);
    const Eigen::Vector3f extent = pose.linear().cwiseAbs() * half;
    const double cell = grid.getResolution();
    const auto offset = (grid.getPosition().array() + 0.5 * grid.getLength() - 0.5 * cell -
                         pose.translation().head<2>().cast<double>().array()).eval();
    const int first_x = std::max(0, int(std::ceil((offset.x() - extent.x()) / cell)));
    const int last_x = std::min(int(heights.rows()) - 1, int(std::floor((offset.x() + extent.x()) / cell)));
    const int first_y = std::max(0, int(std::ceil((offset.y() - extent.y()) / cell)));
    const int last_y = std::min(int(heights.cols()) - 1, int(std::floor((offset.y() + extent.y()) / cell)));
    for (int j = first_y; j <= last_y; ++j) {
      for (int i = first_x; i <= last_x; ++i) {
        const float dz = heights(i, j) - pose.translation().z();
        if (!std::isfinite(dz) || dz < -extent.z())
          continue;
        const Eigen::Vector3f point(offset.x() - i * cell, offset.y() - j * cell, std::min(0.f, dz));
        if (((pose.linear().transpose() * point).cwiseAbs().array() <= half.array()).all())
          return false;
      }
    }
    return true;
  }

  bool executableState(const ob::State *state) const {
    return checker_->isValid(state) && clearsMeasuredColumns(state);
  }

  bool safeBody(const ob::State *state) const {
    return checker_->isBodyValid(state) && clearsMeasuredColumns(state);
  }

  bool executableEdge(const ob::State *from, const ob::State *to) const {
    ob::ScopedState<StateSpace> sample(space_);
    const double step = map_->getMap().getResolution() / 20.0;
    const int count = std::max(1, static_cast<int>(std::ceil(space_->distance(from, to) / step)));
    for (int i = 1; i <= count; ++i) {
      space_->interpolate(from, to, static_cast<double>(i) / count, sample.get());
      if (!executableState(sample.get()))
        return false;
    }
    return true;
  }

  bool executablePath(const og::PathGeometric &path) const {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (path.getStateCount() < 2 || !executableState(path.getState(0)))
      return false;
    for (std::size_t i = 1; i < path.getStateCount(); ++i)
      if (!executableEdge(path.getState(i - 1), path.getState(i)))
        return false;
    return true;
  }

  bool followsPath(const Plan &plan, const nav_msgs::msg::Odometry &odom,
                   bool joining, double age = 0.0, bool before_query = false) const {
    const auto &v = odom.twist.twist.linear;
    const double yaw_rate = odom.twist.twist.angular.z;
    if (std::hypot(v.x, v.y) <= 0.1 && std::abs(yaw_rate) <= 0.1)
      return true;
    const auto &pose = odom.pose.pose;
    const auto &q = pose.orientation;
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d world = rotation * Eigen::Vector3d(v.x, v.y, v.z);
    const Eigen::Vector2d body(pose.position.x, pose.position.y);
    const auto distance = [&](const Eigen::Vector2d &point) {
      double best = std::numeric_limits<double>::infinity();
      for (std::size_t i = 1; i < plan.path.poses.size(); ++i) {
        const auto &a = plan.path.poses[i - 1].pose.position;
        const auto &b = plan.path.poses[i].pose.position;
        const Eigen::Vector2d edge(b.x - a.x, b.y - a.y);
        const Eigen::Vector2d offset(point.x() - a.x, point.y() - a.y);
        const double ratio = edge.squaredNorm() > 1e-12
                                 ? std::clamp(offset.dot(edge) / edge.squaredNorm(), 0.0, 1.0)
                                 : 0.0;
        best = std::min(best, (offset - ratio * edge).squaredNorm());
      }
      return std::sqrt(best);
    };
    const double error = distance(body);
    const double radius = params_->planner.start_goal_search.start_radius;
    if (joining)
      return error <= radius && distance(body + 0.5 * world.head<2>()) <= radius;
    // A deviation in free terrain can be corrected without stopping. Check
    // the measured motion with ART's own checker before allowing recovery.
    // Include the measurement age: the support pose precedes this callback.
    // The braking timer shares this callback group. Cover the time it
    // cannot run while solve() owns the map as well as the stopping time.
    // Just after this check the body can move a full timer period
    // before the next stop request, even if no query is running.
    const double horizon = braking_check_period +
                           params_->planner.plan_time * (before_query ? 2.0 : 1.0) +
                           std::clamp(age, 0.0, 0.5);
    const double projected_error = distance(body + horizon * world.head<2>());
    std::lock_guard<std::mutex> lock(map_mutex_);
    const double tolerance = 0.5 * map_->getMap().getResolution();
    // In a turn a corner can sweep an obstacle even with zero centre error.
    const Eigen::Quaterniond predicted =
        Eigen::AngleAxisd(horizon * yaw_rate, Eigen::Vector3d::UnitZ()) * rotation;
    const Eigen::Vector3d feet =
        Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z) +
        rotation * Eigen::Vector3d(0, 0, params_->robot.feet.offset.z);
    ob::ScopedState<StateSpace> start(space_), next(space_);
    start->setXYZ(feet.x(), feet.y(), feet.z());
    start->rotation().w = q.w;
    start->rotation().x = q.x;
    start->rotation().y = q.y;
    start->rotation().z = q.z;
    const Eigen::Vector3d end =
        Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z) +
        horizon * Eigen::Vector3d(world.x(), world.y(), 0.) +
        predicted * Eigen::Vector3d(0., 0., params_->robot.feet.offset.z);
    next->setXYZ(end.x(), end.y(), end.z());
    next->rotation().w = predicted.w();
    next->rotation().x = predicted.x();
    next->rotation().y = predicted.y();
    next->rotation().z = predicted.z();
    // A sampled StartState may be offset from an invalid stance. Merely
    // moving parallel to the accepted edge is not a recovery. Require a
    // return within half a cell or substantial progress to that edge.
    if (!safeBody(start.get()))
      return projected_error <= tolerance || error - projected_error >= tolerance;
    // This extrapolation sweeps the torso, not the feet of a walking gait.
    // All actual planned edges retain the full ART state validity check.
    const int steps = std::max(1, static_cast<int>(
        std::ceil(space_->distance(start.get(), next.get()) / (0.1 * tolerance))));
    ob::ScopedState<StateSpace> sample(space_);
    for (int i = 1; i <= steps; ++i) {
      space_->interpolate(start.get(), next.get(), static_cast<double>(i) / steps, sample.get());
      if (!safeBody(sample.get()))
        return false;
    }
    return true;
  }

  bool remainingPathValid(const Plan &plan, const geometry_msgs::msg::Point &position,
                          double height) const {
    std::lock_guard<std::mutex> lock(map_mutex_);
    if (plan.path.poses.empty() || !checker_->hasMap())
      return false;
    // A collision-free segment is not a fallback once the robot
    // has reached its last cell. The controller may still be aligning
    // yaw there, so plan_completed alone cannot detect exhaustion.
    const auto &end = plan.path.poses.back().pose.position;
    if (std::hypot(position.x - end.x, position.y - end.y) <= map_->getMap().getResolution())
      return false;
    // Associate with the path segment, not its nearest endpoint. Starting at
    // the closer endpoint can skip an unchecked obstacle in the remaining
    // half of a sparse native ART edge.
    std::size_t segment = 0;
    double fraction = 0.0;
    double distance = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < plan.path.poses.size(); ++i) {
      const auto &a = plan.path.poses[i].pose.position;
      const auto &b = plan.path.poses[i + 1].pose.position;
      const Eigen::Vector2d edge(b.x - a.x, b.y - a.y);
      const Eigen::Vector2d offset(position.x - a.x, position.y - a.y);
      const double ratio = edge.squaredNorm() > 1e-12
                               ? std::clamp(offset.dot(edge) / edge.squaredNorm(), 0.0, 1.0)
                               : 0.0;
      const double d = (offset - ratio * edge).squaredNorm();
      if (d < distance) {
        distance = d;
        segment = i;
        fraction = ratio;
      }
    }
    const auto toFeet = [height](const geometry_msgs::msg::Pose &pose, StateType *state) {
      const auto &q = pose.orientation;
      const Eigen::Vector3d feet =
          Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z) +
          Eigen::Quaterniond(q.w, q.x, q.y, q.z) * Eigen::Vector3d(0, 0, -height);
      state->setXYZ(feet.x(), feet.y(), feet.z());
      state->rotation().w = q.w;
      state->rotation().x = q.x;
      state->rotation().y = q.y;
      state->rotation().z = q.z;
    };
    ob::ScopedState<StateSpace> previous(space_), current(space_), edge_start(space_);
    toFeet(plan.path.poses[segment].pose, edge_start.get());
    if (segment + 1 < plan.path.poses.size()) {
      toFeet(plan.path.poses[segment + 1].pose, current.get());
      space_->interpolate(edge_start.get(), current.get(), fraction, previous.get());
    } else {
      previous = edge_start;
    }
    if (!executableState(previous.get()))
      return false;
    for (std::size_t i = segment + 1; i < plan.path.poses.size(); ++i) {
      toFeet(plan.path.poses[i].pose, current.get());
      if (!executableEdge(previous.get(), current.get()))
        return false;
      previous = current;
    }
    return true;
  }
};
class LocalPlanner : public rclcpp::Node {
  nav_interfaces::TaskGate task_;
  std::unique_ptr<ArtPlanner> planner_;
  using CostService = art_planner_go2::srv::CostQuery;
  rclcpp::Client<CostService>::SharedPtr cost_client_, cached_cost_client_;
  rclcpp::CallbackGroup::SharedPtr cost_callbacks_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr cost_map_pub_;
  std_msgs::msg::Header cost_map_header_;
  bool learned_cost_ = false;

  bool queryCost(const art_planner::MotionCostObjective::EdgeMatrix &edges,
                 art_planner::MotionCostObjective::EdgeMatrix *costs, bool update) {
    if (edges.rows() == 0)
      return true;
    const auto client = update ? cost_client_ : cached_cost_client_;
    if (!client->service_is_ready())
      return false;
    auto request = std::make_shared<CostService::Request>();
    request->header = cost_map_header_;
    request->query_poses.assign(edges.data(), edges.data() + edges.size());
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::seconds(3)) != std::future_status::ready) {
      client->remove_pending_request(future);
      RCLCPP_WARN(get_logger(), "Motion-cost service timed out");
      return false;
    }
    const auto reply = future.get();
    const auto count = static_cast<std::size_t>(edges.rows());
    if (reply->cost_power.size() != count || reply->cost_time.size() != count ||
        reply->cost_risk.size() != count)
      return false;
    for (std::size_t i = 0; i < count; ++i) {
      (*costs)(i, 0) = reply->cost_power[i];
      (*costs)(i, 1) = reply->cost_time[i];
      (*costs)(i, 2) = reply->cost_risk[i];
    }
    return costs->allFinite();
  }
  std::mutex input_mutex_;
  rclcpp::CallbackGroup::SharedPtr sensor_callbacks_;
  grid_map_msgs::msg::GridMap::SharedPtr elevation_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr elevation_sub_;
  nav_msgs::msg::Odometry odom_;
  std::deque<std::pair<double, double>> angular_samples_;
  geometry_msgs::msg::PoseStamped goal_;
  Plan active_plan_;

  bool use_reference_path_ = false;
  double reference_lookahead_ = 0.;
  nav_trajectory::ReferenceRoute route_;
  rclcpp::Subscription<Plan>::SharedPtr reference_sub_;
  bool have_odom_ = false, have_goal_ = false;
  bool first_query_pending_ = false;
  bool waiting_for_braking_ = false;
  grid_map_msgs::msg::GridMap::ConstSharedPtr failed_query_map_;
  double failed_since_ = -1.0, last_failed_stamp_ = -1.0;
  double retry_seconds_;
  double height_, cloud_timeout_, last_odom_ = 0;
  std::string frame_;
  rclcpp::Publisher<Plan>::SharedPtr plan_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr query_states_pub_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_interfaces::msg::NavStatus>::SharedPtr state_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr cancel_sub_;
  rclcpp::Subscription<nav_interfaces::msg::NavPlanStatus>::SharedPtr completed_sub_;
  rclcpp::TimerBase::SharedPtr timer_, braking_timer_;
  // Only the sensor callback group writes this watermark. The planning
  // group retains sole ownership of the task gate and active plan.
  std::atomic<std::uint64_t> stopped_through_{0};
  bool applyStop() {
    if (!task_.cancel(stopped_through_.load()))
      return false;
    have_goal_ = false;
    first_query_pending_ = false;
    active_plan_ = Plan{};
    waiting_for_braking_ = false;
    failed_query_map_.reset();
    return true;
  }
  void state(const std::string &s) {
    if (applyStop())
      return;
    nav_interfaces::msg::NavStatus m;
    m.data = s;
    m.task_id = task_.id();
    state_pub_->publish(m);
  }
  void startGoal(const geometry_msgs::msg::PoseStamped &goal) {
    failed_since_ = -1.0;
    failed_query_map_.reset();
    waiting_for_braking_ = false;
    goal_ = goal;
    have_goal_ = true;
    active_plan_ = Plan{};
    state("PLANNING");
    first_query_pending_ = true;
    tick();
  }
  void tick() {
    if (applyStop())
      return;
    // Upstream spins sensor callbacks while the planning query is running.
    // Copy one consistent input snapshot; only the planning callback owns the
    // roadmap and active plan. The sensor group only signals cancellation.
    nav_msgs::msg::Odometry odom_;
    grid_map_msgs::msg::GridMap::SharedPtr elevation_;
    double last_odom_;
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      if (!this->have_odom_)
        return;
      odom_ = this->odom_;
      elevation_ = this->elevation_;
      last_odom_ = this->last_odom_;
    }
    if (!have_goal_ || !elevation_)
      return;
    // A goal may precede the first local map. Start the one-second
    // cadence only when the first query actually has both inputs.
    if (first_query_pending_) {
      first_query_pending_ = false;
      timer_->reset();
    }
    failed_query_map_.reset();
    if (now().seconds() - last_odom_ > 0.5 ||
        now().seconds() - rclcpp::Time(elevation_->header.stamp).seconds() > cloud_timeout_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000, "Input ages: odom %.3f cloud %.3f",
                           now().seconds() - last_odom_,
                           now().seconds() - rclcpp::Time(elevation_->header.stamp).seconds());
      state("BLOCKED");
      return;
    }
    if (odom_.header.frame_id != frame_ || elevation_->header.frame_id != frame_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
                            "Odometry and cloud must be in configured global_frame");
      state("BLOCKED");
      return;
    }
    auto &p = odom_.pose.pose.position;
    const Eigen::Vector3d start(p.x, p.y, p.z);
    const Eigen::Vector3d goal(goal_.pose.position.x, goal_.pose.position.y, goal_.pose.position.z);
    // Both a route and a direct 3-D goal may share XY with another floor.
    // Terrain projection in the native query must not erase task height here.
    if ((goal - start).norm() < 0.15) {
      have_goal_ = false;
      state("TRAJECTORY_FINISHED");
      return;
    }
    auto &q = odom_.pose.pose.orientation;
    // ART consumes an elevation map. Keep terrain fusion in the upstream
    // elevation mapper rather than reconstructing a short-lived map here.
    auto map = std::make_unique<grid_map::GridMap>();
    if (!grid_map::GridMapRosConverter::fromMessage(*elevation_, *map) ||
        !map->exists("elevation")) {
      state("BLOCKED");
      return;
    }
    // Raw elevation_mapping invalidates uncertain cells through its basic
    // variance layer. ART replaces basic_layers, so preserve that validity
    // before handing the map over instead of treating uncertain heights as known.
    for (grid_map::GridMapIterator it(*map); !it.isPastEnd(); ++it)
      if (!map->isValid(*it))
        map->at("elevation", *it) = NAN;
    // The upstream Basic processor supplies its documented geometric fallback
    // when no learned traversability layer is supplied. Unknown stays unsafe.
    planner_->setMap(std::move(map));
    if (learned_cost_) {
      if (!cost_client_->service_is_ready() || !cached_cost_client_->service_is_ready()) {
        state("BLOCKED");
        return;
      }
      auto cost_map = planner_->processedMap();
      cost_map.convertToDefaultStartIndex();
      auto message = grid_map::GridMapRosConverter::toMessage(cost_map);
      cost_map_header_ = message->header;
      cost_map_pub_->publish(*message);
    }
    // Publish what the collision checker actually uses, including observed,
    // normal and traversability layers. The raw input is /art/elevation_map.
    if (map_pub_->get_subscription_count() > 0) {
      auto processed = planner_->processedMap();
      map_pub_->publish(*grid_map::GridMapRosConverter::toMessage(processed));
    }
    // Run the native periodic query while the previous path remains safe.
    // If its remaining geometry becomes invalid, stop before replacing it.
    if (!planner_->remainingPathValid(active_plan_, p, height_)) {
      active_plan_ = Plan{};
      const auto &twist = odom_.twist.twist;
      if (std::hypot(twist.linear.x, twist.linear.y) > 0.1 || std::abs(twist.angular.z) > 0.1) {
        waiting_for_braking_ = true;
        state("BLOCKED");
        return;
      }
    }
    waiting_for_braking_ = false;
    // Upstream updates the map and roadmap BEFORE querying the robot pose.
    // Taking the start snapshot before map processing adds avoidable start lag,
    // especially when the robot is moving or learned edge costs are evaluated.
    try {
      planner_->prepareCurrentQuery();
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "ART query preparation failed: %s", error.what());
      state("BLOCKED");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      odom_ = this->odom_;
      last_odom_ = this->last_odom_;
    }
    if (odom_.header.frame_id != frame_ || now().seconds() - last_odom_ > 0.5) {
      state("BLOCKED");
      return;
    }
    if (!active_plan_.path.poses.empty() &&
        !planner_->followsPath(active_plan_, odom_, false, now().seconds() - last_odom_, true)) {
      RCLCPP_WARN(get_logger(), "Unsafe motion during ART solve, braking before query");
      active_plan_ = Plan{};
      waiting_for_braking_ = true;
      state("BLOCKED");
      return;
    }
    auto space = std::make_shared<art_planner::Planner::StateSpace>();
    ob::ScopedState<art_planner::Planner::StateSpace> begin(space), end(space);
    // Match upstream PlannerRos: transform the base-to-feet offset in the
    // measured body orientation. The original planner clips goals to its map.
    const Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    const Eigen::Vector3d feet =
        Eigen::Vector3d(p.x, p.y, p.z) + rotation * Eigen::Vector3d(0, 0, -height_);
    // Planner-owned route adapter: keep the subgoal within the local map
    // horizon. ART still projects terrain and checks all sampled states.
    Eigen::Vector3d target = goal;
    Eigen::Vector3d route_tangent = Eigen::Vector3d::Zero();
    if (use_reference_path_) {
      const auto local_map = planner_->processedMap();
      const double horizon = std::max(0.1, 0.5 * local_map.getLength().minCoeff() - 0.5);
      // Bound the arc along the supplied route, not just the straight
      // distance to the rolling-map boundary. Otherwise successive bends
      // can be skipped between two native periodic queries.
      const Eigen::Vector3d position(p.x, p.y, p.z);
      const auto projection = route_.target(position, 0.);
      // Include the distance back to the route in the lookahead.
      // When already outside that range, aim at the projection itself.
      const double budget = std::min(horizon, reference_lookahead_);
      const double remaining = std::max(0., budget - (position - projection).norm());
      target = route_.target(position, remaining, &route_tangent);
    } else {
      target = planner_->localGoal(Eigen::Vector3d(p.x, p.y, p.z), goal);
      route_tangent = target - Eigen::Vector3d(p.x, p.y, p.z);
      // The last step may still be ahead when the terminal pose first
      // enters the grid. Reserve space on the landing for the requested
      // final turn instead of turning the hind legs into the riser.
      if ((target - goal).norm() < 1e-3 && goal.z() - p.z > elevation_->info.resolution * 0.5 &&
          route_tangent.head<2>().norm() > 2.0 * height_)
        target -= height_ * route_tangent.normalized();
    }
    begin->setXYZ(feet.x(), feet.y(), feet.z());
    begin->rotation().w = q.w;
    begin->rotation().x = q.x;
    begin->rotation().y = q.y;
    begin->rotation().z = q.z;
    end->setXYZ(target.x(), target.y(), target.z() - height_);
    auto goal_rotation = goal_.pose.orientation;
    if ((target.head<2>() - goal.head<2>()).norm() > 1e-3) {
      // Terminal orientation belongs to the actual goal. Intermediate
      // queries follow the route tangent or the direct ray, otherwise
      // an east-facing terminal pose can force a backward climb west.
      const double heading = route_tangent.head<2>().squaredNorm() > 1e-12
                                 ? std::atan2(route_tangent.y(), route_tangent.x())
                                 : std::atan2(target.y() - p.y, target.x() - p.x);
      goal_rotation.x = goal_rotation.y = 0.;
      goal_rotation.z = std::sin(heading * 0.5);
      goal_rotation.w = std::cos(heading * 0.5);
      // On an ascent, interpolating a large yaw change over the entire
      // horizon puts the robot sideways on the first step. Request the
      // heading on the landing first, using the same native pose solver.
      const Eigen::Vector3d forward = rotation * Eigen::Vector3d::UnitX();
      if (goal.z() - p.z > height_ &&
          forward.x() * std::cos(heading) + forward.y() * std::sin(heading) < std::sqrt(0.5)) {
        end->setXYZ(p.x, p.y, p.z - height_);
      }
    }
    end->rotation().w = goal_rotation.w;
    end->rotation().x = goal_rotation.x;
    end->rotation().y = goal_rotation.y;
    end->rotation().z = goal_rotation.z;
    planner_->boundQueryGoal(end.get());
    // Optional read-only evidence: exact native query and the input map stamp.
    // No extra map conversion or diagnostics work without a subscriber.
    if (query_states_pub_->get_subscription_count() > 0) {
      geometry_msgs::msg::PoseArray query;
      query.header = elevation_->header;
      for (const auto *state : {begin.get(), end.get()}) {
        geometry_msgs::msg::Pose pose;
        pose.position.x = state->getX();
        pose.position.y = state->getY();
        pose.position.z = state->getZ();
        pose.orientation.w = state->rotation().w;
        pose.orientation.x = state->rotation().x;
        pose.orientation.y = state->rotation().y;
        pose.orientation.z = state->rotation().z;
        query.poses.push_back(pose);
      }
      query_states_pub_->publish(query);
    }
    state(active_plan_.path.poses.empty() ? "PLANNING" : "REPLANNING");
    art_planner::PlannerStatus result;
    try {
      result = planner_->planCurrent(begin, end);
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "ART query failed: %s", error.what());
      state("BLOCKED");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(input_mutex_);
      odom_ = this->odom_;
    }
    if (odom_.header.frame_id != frame_ ||
        now().seconds() - rclcpp::Time(odom_.header.stamp).seconds() > 0.5) {
      state("BLOCKED");
      return;
    }
    if (applyStop())
      return;
    std::optional<og::PathGeometric> accepted;
    bool invalid_curve = false;
    if (result == art_planner::PlannerStatus::SOLVED) {
      auto original = planner_->getSolutionPath(false);
      auto simplified = planner_->getSolutionPath(true);
      if (planner_->executablePath(simplified))
        accepted = std::move(simplified);
      else if (planner_->executablePath(original))
        accepted = std::move(original);
      else {
        invalid_curve = true;
      }
    }
    if (!accepted) {
      const char *reason = invalid_curve ? "INVALID_OUTPUT_EDGE"
                           : result == art_planner::INVALID_START  ? "INVALID_START"
                           : result == art_planner::INVALID_GOAL ? "INVALID_GOAL"
                           : result == art_planner::NO_MAP       ? "NO_MAP"
                                                                 : "NOT_SOLVED";
      // Upstream ART leaves the last published path in the follower when a
      // query fails. Query failure is not itself loss of an executable path.
      // Recheck the remaining path with ART's own checker against the new map.
      const bool can_continue =
          planner_->remainingPathValid(active_plan_, odom_.pose.pose.position, height_);
      if (invalid_curve)
        planner_->recheckRejectedEdges(can_continue);
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "ART query failed: %s; remaining path: %s; collision map: ~/elevation_map", reason,
          can_continue ? "valid" : "unavailable or invalid");
      if (!can_continue && result != art_planner::NO_MAP) {
        const double stamp = rclcpp::Time(elevation_->header.stamp).seconds();
        if (failed_since_ < 0.0 || stamp < last_failed_stamp_ || stamp - last_failed_stamp_ > cloud_timeout_)
          failed_since_ = stamp;
        // Reserve the second half of the existing recovery window for
        // a fresh roadmap if the rolling map repeatedly yields no path.
        // Cross the midpoint once. Never reset the failure deadline here.
        const double midpoint = failed_since_ + 0.5 * retry_seconds_;
        if (result == art_planner::NOT_SOLVED && last_failed_stamp_ < midpoint &&
            stamp >= midpoint && stamp - failed_since_ < retry_seconds_) {
          planner_->recheckRejectedEdges(false);
          RCLCPP_INFO(get_logger(), "Retrying blocked ART query with a fresh roadmap");
        }
        last_failed_stamp_ = stamp;
        if (stamp - failed_since_ >= retry_seconds_) {
          have_goal_ = false;
          RCLCPP_WARN(get_logger(), "Native ART query still returns %s after %.3f seconds", reason,
                      stamp - failed_since_);
          state(std::string("FAILED: native ART query ") + reason);
          return;
        }
        failed_query_map_ = elevation_;
      } else {
        failed_since_ = -1.0;
      }
      state(can_continue ? "ACTIVE" : "BLOCKED");
      return;
    }
    failed_since_ = -1.0;
    const auto &path = *accepted;
    // Upstream Converter::pathOmplToRos publishes these native states directly.
    // Do not insert extra execution waypoints in the interface conversion.
    Plan out;
    out.task_id = task_.id();
    out.representation = Plan::PATH;
    out.use_path_orientation = true;
    out.path.header.frame_id = frame_;
    out.path.header.stamp = now();
    for (std::size_t i = 0; i < path.getStateCount(); i++) {
      auto point = path.getState(i)->as<art_planner::Planner::StateType>();
      geometry_msgs::msg::PoseStamped ps;
      ps.header = out.path.header;
      const Eigen::Quaterniond orientation(point->rotation().w, point->rotation().x,
                                           point->rotation().y, point->rotation().z);
      const Eigen::Vector3d base = Eigen::Vector3d(point->getX(), point->getY(), point->getZ()) +
                                   orientation * Eigen::Vector3d(0, 0, height_);
      ps.pose.position.x = base.x();
      ps.pose.position.y = base.y();
      ps.pose.position.z = base.z();
      ps.pose.orientation.x = point->rotation().x;
      ps.pose.orientation.y = point->rotation().y;
      ps.pose.orientation.z = point->rotation().z;
      ps.pose.orientation.w = point->rotation().w;
      out.path.poses.push_back(ps);
    }
    // A periodic solve can add a vertex beyond the final goal, making
    // the controller reverse in the last few centimetres. Keep the
    // already checked direct approach to the same goal in that case.
    const auto &previous = active_plan_.path.poses;
    if (previous.size() == 2 && out.path.poses.size() > 2) {
      const auto offset = [&](const geometry_msgs::msg::PoseStamped &pose) {
        const auto &v = pose.pose.position;
        return Eigen::Vector3d(v.x - goal.x(), v.y - goal.y(), v.z - goal.z());
      };
      const auto approach = offset(out.path.poses.front());
      const double cell = elevation_->info.resolution;
      if (approach.norm() < height_ && offset(previous.back()).norm() < cell &&
          offset(out.path.poses.back()).norm() < cell &&
          offset(out.path.poses[out.path.poses.size() - 2]).dot(approach) < 0.0 &&
          planner_->remainingPathValid(active_plan_, p, height_)) {
        state("ACTIVE");
        return;
      }
    }
    // Successive queries can choose opposite detours. Never cut across the
    // unchecked space between them at speed. Accept a moving handoff only
    // when the body and its half-period velocity projection fit the new path.
    if (!active_plan_.path.poses.empty() && !planner_->followsPath(out, odom_, true)) {
      if (planner_->remainingPathValid(active_plan_, odom_.pose.pose.position, height_)) {
        state("ACTIVE");
      } else {
        active_plan_ = Plan{};
        waiting_for_braking_ = true;
        state("BLOCKED");
      }
      return;
    }
    // Preserve native StartState recovery: its accepted start may be sampled
    // within start_search_radius of an invalid measured stance. Requiring that
    // measured stance to be valid again here would reject every recovery path.
    // Do not prepend a synthetic pose or silently alter the native geometry.
    // Keep every checked native vertex. The ART follower can change travel
    // direction at a waypoint without discarding the rest of the solution.
    if (applyStop())
      return;
    active_plan_ = out;
    plan_pub_->publish(out);
    state("ACTIVE");
  }

public:
  LocalPlanner() : Node("art_planner_go2") {
    use_reference_path_ = declare_parameter("use_reference_path", false);
    if (use_reference_path_) {
      reference_lookahead_ = declare_parameter("reference_lookahead", 1.5);
      if (!std::isfinite(reference_lookahead_) || reference_lookahead_ <= 0.)
        throw std::invalid_argument("reference_lookahead must be finite and positive");
    }
    frame_ = declare_parameter("global_frame", std::string("map"));
    retry_seconds_ = declare_parameter("solver_retry_seconds", 2.0);
    if (!std::isfinite(retry_seconds_) || retry_seconds_ <= 0.0)
      throw std::invalid_argument("solver_retry_seconds must be finite and positive");
    cloud_timeout_ = declare_parameter("cloud_timeout", 1.0);
    height_ = declare_parameter("body_height", 0.3);
    auto params = std::make_shared<art_planner::Params>();
    params->planner.name =
        declare_parameter("planner_mode", std::string("lazy_prm_star_min_update"));
    if (params->planner.name != "lazy_prm_star_min_update" &&
        params->planner.name != "prm_motion_cost")
      throw std::invalid_argument("Unsupported ART planner_mode");
    learned_cost_ = params->planner.name == "prm_motion_cost";
    params->planner.prm_motion_cost.risk_threshold = 0.5; // upstream ROS params.yaml
    params->planner.traversability_thres = declare_parameter("traversability_threshold", 0.15);
    params->planner.plan_time = declare_parameter("planning_time", 0.2);
    // In upstream 2f3fde6 plan() projects the goal centre onto the
    // height map, then GoalStateRegion offsets XY only. In this port
    // this flag controls a second projection of every sampled offset.
    // The original projection in plan() remains unconditional.
    params->planner.snap_goal_to_map = false;
    params->robot.torso.length = declare_parameter("torso_length", 0.65);
    params->robot.torso.width = declare_parameter("torso_width", 0.31);
    params->robot.torso.height = declare_parameter("torso_height", 0.20);
    params->robot.feet.offset.x = 0.20;
    params->robot.feet.offset.y = 0.14;
    params->robot.feet.offset.z = -height_;
    params->robot.feet.reach.x = 0.15;
    params->robot.feet.reach.y = 0.10;
    params->robot.feet.reach.z = 0.20;
    // Preserve upstream configured recovery of invalid sampled start/goal
    // cells.
    params->planner.start_goal_search.start_radius = declare_parameter("start_search_radius", 0.2);
    params->planner.start_goal_search.goal_radius = declare_parameter("goal_search_radius", 0.5);
    params->planner.start_goal_search.n_iter = declare_parameter("start_goal_samples", 1000);
    params->planner.lazy_prm_star_min_update.invalidate_updated_graph_components = true;
    // Match the upstream ROS parameter file, not the Params struct's fallback
    // defaults: otherwise the directional objective and biased sampling are
    // silently disabled during the ROS 2 port.
    params->objectives.custom_path_length.use_directional_cost = true;
    params->objectives.custom_path_length.max_lon_vel = 0.5;
    params->objectives.custom_path_length.max_lat_vel = 0.1;
    params->objectives.custom_path_length.max_ang_vel = 0.5;
    params->sampler.use_inverse_vertex_density = true;
    params->sampler.use_max_prob_unknown_samples = true;
    params->planner.safety.foothold_margin = 0.3;
    params->planner.safety.foothold_margin_max_hole_size = 0.3;
    params->planner.safety.foothold_margin_max_drop = 0.3;
    params->planner.safety.foothold_margin_max_drop_search_radius = 0.16;
    params->planner.safety.foothold_margin_min_step = 0.3;
    params->planner.safety.foothold_size = 0.1;
    planner_ = std::make_unique<ArtPlanner>(params);
    if (learned_cost_) {
      cost_callbacks_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      cost_client_ = create_client<CostService>("art/cost_query", rmw_qos_profile_services_default,
                                                cost_callbacks_);
      cached_cost_client_ = create_client<CostService>(
          "art/cost_query_no_update", rmw_qos_profile_services_default, cost_callbacks_);
      cost_map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("art/cost_map", 5);
      planner_->setMotionCosts(
          [this](const auto &edges, auto *costs) { return queryCost(edges, costs, true); },
          [this](const auto &edges, auto *costs) { return queryCost(edges, costs, false); });
    }
    plan_pub_ = create_publisher<Plan>("local_plan", 10);
    query_states_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("~/query_states", 10);
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>("~/elevation_map", 1);
    state_pub_ = create_publisher<nav_interfaces::msg::NavStatus>("nav/planner_state", 10);
    sensor_callbacks_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions sensor_options;
    sensor_options.callback_group = sensor_callbacks_;
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "odom", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::SharedPtr m) {
          std::lock_guard<std::mutex> lock(input_mutex_);
          odom_ = *m;
          have_odom_ = true;
          last_odom_ = rclcpp::Time(m->header.stamp).seconds();
          // Predict the footprint with the mean yaw rate over one
          // lidar sweep. A single gait impulse is not a sustained turn.
          // Keep the latest pose and linear velocity for the query.
          if (!angular_samples_.empty() && last_odom_ <= angular_samples_.back().first)
            angular_samples_.clear();
          angular_samples_.emplace_back(last_odom_, m->twist.twist.angular.z);
          while (angular_samples_.front().first < last_odom_ - 0.10)
            angular_samples_.pop_front();
          double sum = 0.;
          for (const auto &sample : angular_samples_)
            sum += sample.second;
          odom_.twist.twist.angular.z = sum / angular_samples_.size();
        },
        sensor_options);
    elevation_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
        "elevation_map", 1,
        [this](grid_map_msgs::msg::GridMap::SharedPtr m) {
          std::lock_guard<std::mutex> lock(input_mutex_);
          if (m->header.frame_id == frame_)
            elevation_ = m;
        },
        sensor_options);
    reference_sub_ = create_subscription<Plan>(
        "global_plan", 10, [this](Plan::ConstSharedPtr msg) {
          applyStop();
          if (!use_reference_path_) {
            if (msg->path.poses.size() != 1)
              return;
            if (!task_.accept(msg->task_id))
              return;
            if (msg->path.header.frame_id != frame_) {
              state("FAILED");
              return;
            }
            startGoal(msg->path.poses.front());
            return;
          }
          if (!task_.accept(msg->task_id))
            return;
          if (msg->path.header.frame_id != frame_)
            return;
          std::vector<Eigen::Vector3d> points;
          for (const auto &pose : msg->path.poses) {
            if (!pose.header.frame_id.empty() && pose.header.frame_id != frame_)
              return;
            const auto &p = pose.pose.position;
            points.emplace_back(p.x, p.y, p.z);
          }
          if (!route_.assign(points))
            return;
          startGoal(msg->path.poses.back());
        });
    cancel_sub_ = create_subscription<nav_interfaces::msg::NavStop>(
        "nav/stop", 10, [this](nav_interfaces::msg::NavStop::SharedPtr m) {
          // Observe a stop immediately even during a blocking OMPL query.
          if (m->data && m->task_id > stopped_through_.load())
            stopped_through_.store(m->task_id);
        }, sensor_options);
    completed_sub_ = create_subscription<nav_interfaces::msg::NavPlanStatus>(
        "controller/plan_completed", 10, [this](nav_interfaces::msg::NavPlanStatus::SharedPtr m) {
          if (m->completed && m->task_id == task_.id() && m->task_id == active_plan_.task_id &&
              m->header == active_plan_.path.header) {
            active_plan_ = Plan{};
            // Request the next segment as soon as this one finishes. tick()
            // still checks the measured braking state before a new query.
            tick();
          }
        });
    // The regular query period is one second. Resume a deferred query when
    // braking finishes instead of waiting another entire planning period.
    braking_timer_ =
        rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(braking_check_period), [this] {
          if (applyStop() || !have_goal_)
            return;
          if (first_query_pending_) {
            tick();
            return;
          }
          if (!active_plan_.path.poses.empty()) {
            nav_msgs::msg::Odometry measured;
            {
              std::lock_guard<std::mutex> lock(input_mutex_);
              measured = odom_;
            }
            const double age = now().seconds() - rclcpp::Time(measured.header.stamp).seconds();
            if (!planner_->followsPath(active_plan_, measured, false, age)) {
              RCLCPP_WARN(get_logger(), "Body diverging from ART path, stopping before replanning");
              active_plan_ = Plan{};
              waiting_for_braking_ = true;
              state("BLOCKED");
              return;
            }
          }
          if (!waiting_for_braking_ && !failed_query_map_)
            return;
          {
            std::lock_guard<std::mutex> lock(input_mutex_);
            if (failed_query_map_ && elevation_ == failed_query_map_)
              return;
            const auto &v = odom_.twist.twist;
            if (std::hypot(v.linear.x, v.linear.y) > 0.1 || std::abs(v.angular.z) > 0.1)
              return;
          }
          waiting_for_braking_ = false;
          tick();
        });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(1.0),
                                  [this] { tick(); });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LocalPlanner>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
}
