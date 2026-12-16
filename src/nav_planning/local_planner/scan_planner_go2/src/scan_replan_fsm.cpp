#include <rclcpp/create_timer.hpp>

#include <scan_planner_go2/scan_replan_fsm.h>
#include <bspline_opt/collision_sampling.h>
#include <cmath>
#include <stdexcept>

namespace {
constexpr auto collision_period = std::chrono::milliseconds(50);
template <typename T>
T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value) {
  if (!node->has_parameter(name))
    node->declare_parameter<T>(name, default_value);
  return node->get_parameter(name).get_value<T>();
}
} // namespace

namespace scan_planner {

void SCANReplanFSM::init(rclcpp::Node *node) {
  node_ = node;
  current_wp_ = 0;
  exec_state_ = FSM_EXEC_STATE::INIT;
  trigger_ = false;
  have_target_ = false;
  have_odom_ = false;
  have_new_target_ = false;
  rviz_odom_ready_ = false;
  go2_execution_frozen_ = false;
  flag_escape_emergency_ = true;
  need_hover_stop_ = false;
  replan_fail_count_ = 0;
  last_freeze_update_time_ = node_->now();

  /*  fsm param  */
  navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
  replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
  no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
  planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
  emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
  enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
  max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
  generation_retry_seconds_ = load_parameter<double>(node_, "fsm.generation_retry_seconds", 0.0);
  reference_path_min_dist_ = load_parameter<double>(node_, "fsm.reference_path_min_dist", 0.2);
  if (!std::isfinite(reference_path_min_dist_) || reference_path_min_dist_ < 0.0)
    throw std::invalid_argument("fsm.reference_path_min_dist must be finite and nonnegative");
  self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
  self_inflation_z_down_ =
      load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
  self_double_cylinder_radius_ =
      load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
  self_double_cylinder_offset_ =
      load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
  body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.4);
  self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

  if (navi_mode_ == NAVI_MODE::PRESET_TARGET) {
    const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
    if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
      throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
    waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
    preset_waypoints_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++) {
      preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                             flat_waypoints[3 * i + 2]);
    }
  }

  /* initialize main modules */
  visualization_.reset(new PlanningVisualization(node_));
  planner_manager_.reset(new SCANPlannerManager);
  planner_manager_->initPlanModules(node_, visualization_);
  reference_ = std::make_unique<ReferenceTrajectory>(node_, planner_manager_->pp_.max_vel_);
  state_pub_ = node_->create_publisher<nav_interfaces::msg::NavStatus>("nav/planner_state", 10);
  stop_sub_ = node_->create_subscription<nav_interfaces::msg::NavStop>(
      "nav/stop", 10, [this](const nav_interfaces::msg::NavStop::SharedPtr msg) {
        if (!msg->data || !task_.cancel(msg->task_id))
          return;
        have_target_ = false;
        have_new_target_ = false;
        trigger_ = false;
        changeFSMExecState(WAIT_TARGET, "CANCEL");
      });

  /* callback */
  exec_timer_ =
      rclcpp::create_timer(node_, node_->get_clock(), rclcpp::Duration::from_seconds(0.01),
                           std::bind(&SCANReplanFSM::execFSMCallback, this));
  safety_timer_ =
      rclcpp::create_timer(node_, node_->get_clock(), rclcpp::Duration(collision_period),
                           std::bind(&SCANReplanFSM::checkCollisionCallback, this));
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "body_pose", rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
  go2_execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      "controller/execution_frozen", 10,
      std::bind(&SCANReplanFSM::go2ExecutionFrozenCallback, this, std::placeholders::_1));

  local_plan_pub_ = node_->create_publisher<nav_interfaces::msg::NavPlan>("local_plan", 10);
  data_disp_pub_ =
      node_->create_publisher<scan_planner_go2::msg::DataDisp>("planning/data_display", 100);
  self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
      "self_inflation", rclcpp::QoS(1).reliable().transient_local());

  if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
    plan_sub_ = node_->create_subscription<nav_interfaces::msg::NavPlan>(
        "global_plan", 10, [this](nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
          if (msg->path.poses.size() != 1 || msg->path.header.frame_id != self_inflation_frame_id_)
            return;
          if (!task_.accept(msg->task_id)) return;
          auto pose = std::make_shared<geometry_msgs::msg::PoseStamped>();
          *pose = msg->path.poses.front();
          rvizGoalCallback(pose);
        });
  else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    plan_sub_ = node_->create_subscription<nav_interfaces::msg::NavPlan>(
        "global_plan", 10, [this](nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
          if (msg->path.poses.size() < 2 || msg->path.header.frame_id != self_inflation_frame_id_)
            return;
          if (!task_.accept(msg->task_id)) return;
          pathCallback(std::make_shared<nav_msgs::msg::Path>(msg->path));
        });
}

void SCANReplanFSM::planGlobalTrajbyGivenWps() {
  std::vector<Eigen::Vector3d> wps = preset_waypoints_;

  for (size_t i = 0; i < wps.size(); i++) {
    visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
  }

  active_waypoints_ = wps;
  current_wp_ = 0;
  trigger_ = true;
  init_pt_ = odom_pos_;

  if (planNextWaypoint()) {
    changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
  } else {
    RCLCPP_ERROR(node_->get_logger(),
                 "Unable to generate global trajectory to first preset waypoint");
  }
}

void SCANReplanFSM::rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg) {
  if (!msg)
    return;

  if (!rviz_odom_ready_) {
    RCLCPP_WARN(node_->get_logger(), "Ignore RViz goal before receiving initial body pose");
    return;
  }

  auto path = std::make_shared<nav_msgs::msg::Path>();
  path->header = msg->header;
  path->poses.push_back(*msg);
  waypointCallback(path);
}

void SCANReplanFSM::waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg) {
  if (!msg || msg->poses.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "Empty waypoint message; ignoring");
    return;
  }

  cout << "Triggered!" << endl;
  trigger_ = true;
  init_pt_ = odom_pos_;

  bool success = false;
  end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y,
      msg->poses[0].pose.position.z;
  success = reference_->planGlobalTraj(odom_pos_, end_pt_);

  visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

  if (success) {

    /*** display ***/
    constexpr double step_size_t = 0.1;
    int i_end = floor(reference_->global_data_.global_duration_ / step_size_t);
    vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++) {
      gloabl_traj[i] = reference_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;

    /*** FSM ***/
    if (exec_state_ == WAIT_TARGET)
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    else if (exec_state_ == EXEC_TRAJ)
      changeFSMExecState(REPLAN_TRAJ, "TRIG");

    // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    nav_interfaces::msg::NavStatus status;
    status.data = "FAILED: no feasible reference trajectory";
    status.task_id = task_.id();
    state_pub_->publish(status);
  }
}

bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints) {
  if (waypoints.size() < 2) {
    RCLCPP_WARN(node_->get_logger(), "Reference path requires at least two points");
    return false;
  }

  end_pt_ = waypoints.back();
  std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

  for (size_t i = 0; i < waypoints.size(); i++) {
    visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
  }

  bool success = reference_->planGlobalTrajWaypoints(
      waypoints.front(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), reference_waypoints,
      Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

  if (!success) {
    RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
    return false;
  }

  constexpr double step_size_t = 0.1;
  int i_end = floor(reference_->global_data_.global_duration_ / step_size_t);
  std::vector<Eigen::Vector3d> gloabl_traj(i_end);
  for (int i = 0; i < i_end; i++) {
    gloabl_traj[i] = reference_->global_data_.global_traj_.evaluate(i * step_size_t);
  }

  end_vel_.setZero();
  have_target_ = true;
  have_new_target_ = true;
  visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
  visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3,
                                   static_cast<int>(waypoints.size()) - 1);

  return true;
}

bool SCANReplanFSM::planNextWaypoint() {
  if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size()) {
    RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
    return false;
  }

  end_pt_ = active_waypoints_[current_wp_];
  setStartStateFromOdomOrCurrentTraj();

  bool success = reference_->planGlobalTraj(start_pt_, end_pt_);

  if (!success) {
    RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                 navi_mode_, current_wp_ + 1);
    return false;
  }

  constexpr double step_size_t = 0.1;
  int i_end = floor(reference_->global_data_.global_duration_ / step_size_t);
  std::vector<Eigen::Vector3d> gloabl_traj(i_end);
  for (int i = 0; i < i_end; i++) {
    gloabl_traj[i] = reference_->global_data_.global_traj_.evaluate(i * step_size_t);
  }

  end_vel_.setZero();
  have_target_ = true;
  have_new_target_ = true;
  visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
  visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
  RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
              navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1),
              end_pt_(2));

  return true;
}

bool SCANReplanFSM::isWaypointSequenceMode() const {
  return navi_mode_ == NAVI_MODE::PRESET_TARGET;
}

void SCANReplanFSM::pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg) {
  if (!msg || msg->poses.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "[pathCallback] Received empty global_plan, ignore.");
    return;
  }

  if (!have_odom_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "[pathCallback] No odometry yet, cannot plan global trajectory.");
    return;
  }

  trigger_ = true;
  end_pt_ << msg->poses.back().pose.position.x, msg->poses.back().pose.position.y,
      msg->poses.back().pose.position.z;

  std::vector<Eigen::Vector3d> waypoints;
  waypoints.reserve(msg->poses.size());
  const double min_dist = reference_path_min_dist_;
  Eigen::Vector3d last_wp;
  bool first = true;

  for (const auto &pose_stamped : msg->poses) {
    Eigen::Vector3d wp;
    wp(0) = pose_stamped.pose.position.x;
    wp(1) = pose_stamped.pose.position.y;
    wp(2) = pose_stamped.pose.position.z;

    if (first || (wp - last_wp).norm() >= min_dist) {
      waypoints.push_back(wp);
      last_wp = wp;
      first = false;
    }
  }

  if ((waypoints.back() - end_pt_).norm() > 1e-6)
    waypoints.push_back(end_pt_);

  bool success = planGlobalTrajByWaypoints(waypoints);

  if (success) {
    /*** FSM ***/
    if (exec_state_ == WAIT_TARGET) {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    } else if (exec_state_ == EXEC_TRAJ) {
      changeFSMExecState(REPLAN_TRAJ, "TRIG");
    }

    RCLCPP_INFO(node_->get_logger(), "==========================================\n");
  } else {
    RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    nav_interfaces::msg::NavStatus status;
    status.data = "FAILED: no feasible reference trajectory";
    status.task_id = task_.id();
    state_pub_->publish(status);
  }
}

void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg) {
  odom_stamp_ns_ = rclcpp::Time(msg->header.stamp).nanoseconds();
  odom_pos_(0) = msg->pose.pose.position.x;
  odom_pos_(1) = msg->pose.pose.position.y;
  odom_pos_(2) = msg->pose.pose.position.z;

  if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_odom_ready_) {
    rviz_odom_ready_ = true;
    RCLCPP_INFO(node_->get_logger(), "Ready for RViz goals with explicit XYZ coordinates");
  }

  odom_vel_(0) = msg->twist.twist.linear.x;
  odom_vel_(1) = msg->twist.twist.linear.y;
  odom_vel_(2) = msg->twist.twist.linear.z;

  //odom_acc_ = estimateAcc( msg );

  odom_orient_.w() = msg->pose.pose.orientation.w;
  odom_orient_.x() = msg->pose.pose.orientation.x;
  odom_orient_.y() = msg->pose.pose.orientation.y;
  odom_orient_.z() = msg->pose.pose.orientation.z;

  odom_vel_ = odom_orient_.normalized().toRotationMatrix() * odom_vel_;
  have_odom_ = true;
  publishSelfInflationMarker();
  if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_) {
    preset_started_ = true;
    planGlobalTrajbyGivenWps();
  }
}

void SCANReplanFSM::refreshLatestOdometry() {
  // Timers and subscriptions share the single-threaded executor. A ready
  // timer may run before a pending odometry callback after an expensive solve
  // or map update. Consume the depth-one DDS sample before making a decision,
  // without nested spinning or concurrent access to planner/map state.
  nav_msgs::msg::Odometry latest;
  rclcpp::MessageInfo information;
  if (!odom_sub_->take(latest, information))
    return;
  const double previous_age = node_->now().seconds() - odom_stamp_ns_ * 1e-9;
  odometryCallback(std::make_shared<nav_msgs::msg::Odometry>(std::move(latest)));
  if (node_->get_parameter("grid_map.debug_collision_changes").as_bool()) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                        "Decision odometry refresh: previous_age=%.6f latest_age=%.6f",
                        previous_age, node_->now().seconds() - odom_stamp_ns_ * 1e-9);
  }
}

void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg) {
  go2_execution_frozen_ = msg->data;
}

void SCANReplanFSM::updateLocalTrajTimeFreeze() {
  const rclcpp::Time now = node_->now();
  double dt = (now - last_freeze_update_time_).seconds();
  last_freeze_update_time_ = now;

  if (dt <= 0.0 || dt > 0.2)
    return;

  LocalTrajData *info = &planner_manager_->local_data_;
  if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
    info->start_time_ += rclcpp::Duration::from_seconds(dt);
}

double SCANReplanFSM::getOdomYaw() const {
  Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
  if (heading.head<2>().squaredNorm() < 1e-8)
    return 0.0;
  return std::atan2(heading(1), heading(0));
}

double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from,
                                             const Eigen::Vector3d &to) const {
  Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
  if (diff.squaredNorm() < 1e-8)
    return getOdomYaw();
  return std::atan2(diff(1), diff(0));
}

void SCANReplanFSM::publishSelfInflationMarker() {
  const double radius = std::max(0.0, self_double_cylinder_radius_);
  const double z_up = std::max(0.0, self_inflation_z_up_);
  const double z_down = std::max(0.0, self_inflation_z_down_);
  const double height = std::max(1e-3, z_up + z_down);

  visualization_msgs::msg::Marker marker;
  marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
  marker.header.stamp = node_->now();
  marker.ns = "self_inflation";
  marker.type = visualization_msgs::msg::Marker::CYLINDER;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 2.0 * radius;
  marker.scale.y = 2.0 * radius;
  marker.scale.z = height;
  marker.color.r = 0.1;
  marker.color.g = 0.6;
  marker.color.b = 1.0;
  marker.color.a = 0.4;
  marker.lifetime = rclcpp::Duration::from_seconds(0.2);

  Eigen::Vector3d center = odom_pos_;
  center(2) += 0.5 * (z_up - z_down);

  Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
  Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
  Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

  marker.id = 0;
  marker.pose.position.x = front(0);
  marker.pose.position.y = front(1);
  marker.pose.position.z = front(2);
  self_inflation_pub_->publish(marker);

  marker.id = 1;
  marker.pose.position.x = rear(0);
  marker.pose.position.y = rear(1);
  marker.pose.position.z = rear(2);
  self_inflation_pub_->publish(marker);
}

void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call) {

  if ((new_state == GEN_NEW_TRAJ || new_state == REPLAN_TRAJ) && exec_state_ != new_state) {
    generation_start_ = node_->now();
    longest_failed_attempt_ = 0.0;
  }
  if (new_state == exec_state_)
    continuously_called_times_++;
  else
    continuously_called_times_ = 1;

  static string state_str[7] = {"INIT",        "WAIT_TARGET", "GEN_NEW_TRAJ",
                                "REPLAN_TRAJ", "EXEC_TRAJ",   "EMERGENCY_STOP"};
  int pre_s = int(exec_state_);
  exec_state_ = new_state;
  nav_interfaces::msg::NavStatus state;
  const char *names[] = {"WAITING",    "WAITING", "PLANNING",
                         "REPLANNING", "ACTIVE",  "EMERGENCY_STOP"};
  state.data = names[static_cast<int>(new_state)];
  if (pos_call == "finishProcess")
    state.data = "FAILED: no feasible trajectory after retry limit";
  else if (pos_call == "NO_MAP")
    state.data = "FAILED: no initial map observation";
  else if (pos_call == "TRAJECTORY_END")
    state.data = "TRAJECTORY_FINISHED";
  state.task_id = task_.id();
  state_pub_->publish(state);
  cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)]
       << endl;
}

std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls() {
  return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
}

void SCANReplanFSM::printFSMExecState() {
  static string state_str[7] = {"INIT",        "WAIT_TARGET", "GEN_NEW_TRAJ",
                                "REPLAN_TRAJ", "EXEC_TRAJ",   "EMERGENCY_STOP"};

  cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
}

void SCANReplanFSM::execFSMCallback() {
  refreshLatestOdometry();
  updateLocalTrajTimeFreeze();
  bool failed_generation = false;

  static int fsm_num = 0;
  fsm_num++;
  if (fsm_num == 100) {
    printFSMExecState();
    if (!have_odom_)
      cout << "no odom." << endl;
    if (!trigger_)
      cout << "wait for goal." << endl;
    fsm_num = 0;
  }

  // reboundReplan rejects starts within 0.2 m of its target. When the
  // current spline already stops at the requested point, let the controller
  // finish it instead of issuing the same rejected request at 100 Hz.
  // Collision monitoring remains independent in checkCollisionCallback().
  const auto on_terminal_approach = [this]() {
    auto &trajectory = planner_manager_->local_data_;
    if (trajectory.collision_free_prefix_ ||
        (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size()))
      return false;
    const double duration = trajectory.duration_;
    const double elapsed = (node_->now() - trajectory.start_time_).seconds();
    Eigen::Vector3d start = odom_pos_;
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && elapsed <= duration + 0.2)
      start = trajectory.position_traj_.evaluateDeBoorT(std::clamp(elapsed, 0., duration));
    return (start - end_pt_).norm() < 0.2 &&
           (trajectory.position_traj_.evaluateDeBoorT(duration) - end_pt_).norm() <
               no_replan_thresh_ &&
           trajectory.velocity_traj_.evaluateDeBoorT(duration).norm() <= 0.01;
  };
  switch (exec_state_) {
  case INIT: {
    if (!have_odom_) {
      return;
    }
    if (!trigger_) {
      return;
    }
    changeFSMExecState(WAIT_TARGET, "FSM");
    break;
  }

  case WAIT_TARGET: {
    if (!have_target_)
      return;
    else {
      changeFSMExecState(GEN_NEW_TRAJ, "FSM");
    }
    break;
  }

  case GEN_NEW_TRAJ: {
    // A timer tick can arrive late after map integration. Check the
    // remaining budget again before entering a synchronous solve.
    if (replan_fail_count_ > 0) {
      finishProcess();
      if (exec_state_ != GEN_NEW_TRAJ)
        return;
    }
    // The first pose may precede both the registered scan and the timer
    // that fuses it. Do not run rebound against an untouched grid.
    if (!planner_manager_->grid_map_->hasFusedObservation()) {
      if (generation_retry_seconds_ > 0.0 &&
          (node_->now() - generation_start_).seconds() >= generation_retry_seconds_) {
        have_target_ = false;
        trigger_ = false;
        changeFSMExecState(WAIT_TARGET, "NO_MAP");
      }
      return;
    }
    setStartStateFromOdomOrCurrentTraj();

    // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
    // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
    // start_yaw_(1) = start_yaw_(2) = 0.0;

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    const auto attempt_start = node_->now();
    bool success = callReboundReplan(true, flag_random_poly_init);
    if (success) {

      replan_fail_count_ = 0;
      changeFSMExecState(EXEC_TRAJ, "FSM");
      flag_escape_emergency_ = true;
    } else {
      longest_failed_attempt_ = std::max(longest_failed_attempt_,
                                       (node_->now() - attempt_start).seconds());
      failed_generation = true;
      replan_fail_count_++;
      changeFSMExecState(GEN_NEW_TRAJ, "FSM");
    }
    break;
  }

  case REPLAN_TRAJ: {

    if (on_terminal_approach()) {
      changeFSMExecState(EXEC_TRAJ, "TERMINAL_APPROACH");
      break;
    }
    if (planFromCurrentTraj()) {
      replan_fail_count_ = 0;
      changeFSMExecState(EXEC_TRAJ, "FSM");
    } else {
      replan_fail_count_++;
      const auto &trajectory = planner_manager_->local_data_;
      const double elapsed = (node_->now() - trajectory.start_time_).seconds();
      const double remaining = trajectory.duration_ - elapsed;
      const double speed = std::max(odom_vel_.norm(),
          trajectory.velocity_traj_.evaluateDeBoorT(
              std::clamp(elapsed, 0.0, trajectory.duration_)).norm());
      const double stopping_time = speed / planner_manager_->pp_.max_acc_;
      // A truncated prefix ends before a known collision. Once its tail has
      // been removed the safety timer cannot see that collision anymore.
      // Keep the same emergency horizon on a failed handover, including
      // one monitoring period for the next synchronous replacement attempt.
      const double stop_horizon = trajectory.collision_free_prefix_
          ? std::max(stopping_time, emergency_time_) +
                std::chrono::duration<double>(collision_period).count()
          : stopping_time + 0.01;
      const bool moving_endpoint =
          trajectory.velocity_traj_.evaluateDeBoorT(trajectory.duration_).norm() > 0.01;
      // A local trajectory with nonzero terminal velocity assumes a successor.
      // If replanning failed, do not execute it to expiry and demand an
      // instantaneous stop beside an obstacle. Reserve the stopping horizon.
      // A zero-velocity endpoint can otherwise mask a long sequence of
      // failed replacements. Bound this phase too, then use the normal
      // stop and restart from measured odometry. Keep the native solver.
      const auto now = node_->now();
      if (now < generation_start_)
        generation_start_ = now;
      const double retry_time = (now - generation_start_).seconds();
      if (generation_retry_seconds_ > 0.0 && retry_time >= generation_retry_seconds_) {
        flag_escape_emergency_ = true;
        RCLCPP_WARN(node_->get_logger(),
                    "No replacement trajectory for %.3f s: brake and regenerate", retry_time);
        changeFSMExecState(EMERGENCY_STOP, "REPLAN_TIMEOUT");
      } else if (moving_endpoint && remaining <= stop_horizon) {
        flag_escape_emergency_ = true;
        RCLCPP_WARN(node_->get_logger(),
                    "No replacement trajectory: stop before expiry (remaining=%.3f, stop horizon=%.3f)",
                    remaining, stop_horizon);
        changeFSMExecState(EMERGENCY_STOP, "TRAJECTORY_EXPIRY");
      } else {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
    }

    break;
  }

  case EXEC_TRAJ: {
    /* determine if need to replan */
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    t_cur = min(info->duration_, t_cur);

    Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

    // A collision-truncated prefix is not the requested destination. Its
    // displacement can stay below the native replan distance for its lifetime.
    if (info->collision_free_prefix_) {
      const double speed = std::max(odom_vel_.norm(),
          info->velocity_traj_.evaluateDeBoorT(std::max(0.0, t_cur)).norm());
      const double reserve = emergency_time_ + speed / planner_manager_->pp_.max_acc_;
      if (t_cur >= info->duration_ - reserve) {
        changeFSMExecState(REPLAN_TRAJ, "PREFIX_SUCCESSOR");
        return;
      }
    }


    if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size() &&
        (end_pt_ - odom_pos_).norm() < 0.5) {
      current_wp_++;
      if (planNextWaypoint()) {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }
      replan_fail_count_++;
      changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      return;
    }

    /* && (end_pt_ - pos).norm() < 0.5 */
    if (t_cur > info->duration_ - 1e-2) {
      if (isWaypointSequenceMode() && current_wp_ + 1 < (int)active_waypoints_.size()) {
        current_wp_++;
        if (planNextWaypoint()) {
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          return;
        }
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        return;
      }

      if (isWaypointSequenceMode()) {
        active_waypoints_.clear();
        current_wp_ = 0;
      }

      have_target_ = false;

      changeFSMExecState(WAIT_TARGET, "TRAJECTORY_END");
      return;
    } else if ((end_pt_ - pos).norm() < no_replan_thresh_ || on_terminal_approach()) {
      // cout << "near end" << endl;
      return;
    } else if ((info->start_pos_ - pos).norm() < replan_thresh_) {
      // cout << "near start" << endl;
      return;
    } else {
      changeFSMExecState(REPLAN_TRAJ, "FSM");
    }
    break;
  }

  case EMERGENCY_STOP: {

    if (flag_escape_emergency_) // Avoiding repeated calls
    {
      callEmergencyStop(odom_pos_);
    } else {
      if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1) {
        RCLCPP_INFO(node_->get_logger(),
                    "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
        need_hover_stop_ = false;
        have_target_ = false;
        trigger_ = false;
        changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
      }
    }

    flag_escape_emergency_ = false;
    break;
  }
  }

  finishProcess();
  // Only capture in the same callback as the failed solve. A later timer
  // can see an updated map even if no subsequent plan was requested.
  if (failed_generation && exec_state_ == EMERGENCY_STOP)
    planner_manager_->recordTerminalMap();

  data_disp_.header.stamp = node_->now();
  data_disp_pub_->publish(data_disp_);
}

void SCANReplanFSM::finishProcess() {
  // Bound consecutive retries while stopped. The replacement phase
  // uses the same duration to request braking before regeneration.
  bool expired = false;
  if (exec_state_ == GEN_NEW_TRAJ && generation_retry_seconds_ > 0.0 && replan_fail_count_ > 0) {
    const auto now = node_->now();
    if (now < generation_start_) {
      generation_start_ = now;
      longest_failed_attempt_ = 0.0;
    }
    // Stopped solves run to completion. Reserve enough time to repeat the
    // slowest failed call observed in this generation phase.
    const double remaining = generation_retry_seconds_ - (now - generation_start_).seconds();
    expired = remaining <= longest_failed_attempt_;
  }
  if (expired || replan_fail_count_ >= max_replan_fail_count_) {
    RCLCPP_WARN(node_->get_logger(),
                "Replan failed %d times; emergency stop and wait for a new target",
                replan_fail_count_);
    replan_fail_count_ = 0;
    need_hover_stop_ = true;
    flag_escape_emergency_ = true;
    changeFSMExecState(EMERGENCY_STOP, "finishProcess");
  }
}

bool SCANReplanFSM::planFromCurrentTraj() {
  // All replacement seeds share one monitor period. Map fusion and
  // collision checks run on this same executor while the old plan moves.
  replan_deadline_ = std::chrono::steady_clock::now() + collision_period;
  LocalTrajData *info = &planner_manager_->local_data_;
  rclcpp::Time time_now = node_->now();
  double t_cur = (time_now - info->start_time_).seconds();
  // A completed local trajectory is no longer an executable boundary state.
  // Upstream clamps forever to its endpoint, which may still have cruise
  // velocity. After failed replans this repeatedly seeds a moving state even
  // though execution has stopped. Keep native spline continuity while valid;
  // after expiry restart from measured odometry, without changing the guide.
  if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && t_cur > info->duration_ + 0.2) {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                         "Reference-mode local trajectory expired; replan from measured odometry");
    if (callReboundReplan(true, false))
      return true;
    return callReboundReplan(true, true);
  }
  t_cur = std::min(std::max(t_cur, 0.0), info->duration_);

  //cout << "info->velocity_traj_=" << info->velocity_traj_.get_control_points() << endl;

  if (navi_mode_ == NAVI_MODE::REFERENCE_PATH) {
    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
    bool success = callReboundReplan(false, false);
    if (!success)
      success = callReboundReplan(true, false);
    if (!success)
      success = callReboundReplan(true, true);
    return success;
  }

  start_pt_ = odom_pos_;
  start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
  start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

  if (node_->get_parameter("manager.debug_direct_segment").as_bool()) {
    const Eigen::Vector3d reference_pos = info->position_traj_.evaluateDeBoorT(t_cur);
    const double reference_yaw = collisionTangentYaw(
        info->velocity_traj_.evaluateDeBoorT(t_cur), getOdomYaw());
    auto map = planner_manager_->grid_map_;
    RCLCPP_INFO(node_->get_logger(),
                "Replan-state diagnostic: reference=[%.4f %.4f %.4f] "
                "actual=[%.4f %.4f %.4f] error=%.4f actual_yaw=%.4f reference_yaw=%.4f "
                "actual_occupancy=%d reference_occupancy=%d",
                reference_pos.x(), reference_pos.y(), reference_pos.z(),
                odom_pos_.x(), odom_pos_.y(), odom_pos_.z(), (reference_pos - odom_pos_).norm(),
                getOdomYaw(), reference_yaw,
                map->getInflateOccupancy(odom_pos_, getOdomYaw()),
                map->getInflateOccupancy(reference_pos, reference_yaw));
  }

  const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
  if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0) {
    start_vel_.setZero();
    start_acc_.setZero();
  }

  if (!reference_->planGlobalTraj(start_pt_, end_pt_)) {
    RCLCPP_ERROR(node_->get_logger(),
                 "[navi_mode=%d] Unable to refresh global trajectory from odom to current target",
                 navi_mode_);
    return false;
  }

  bool success = callReboundReplan(true, false);
  if (!success) {
    success = callReboundReplan(true, true);
    if (!success)
      return false;
  }

  return true;
}

void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj() {
  start_pt_ = odom_pos_;
  start_vel_ = odom_vel_;
  start_acc_.setZero();

  LocalTrajData *info = &planner_manager_->local_data_;
  if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
    return;

  const double raw_t_cur = (node_->now() - info->start_time_).seconds();
  if (raw_t_cur < -1e-3 || raw_t_cur > info->duration_ + 0.2)
    return;

  const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
  start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
  start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

  const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
  if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0) {
    start_vel_.setZero();
    start_acc_.setZero();
  }
}

void SCANReplanFSM::checkCollisionCallback() {
  refreshLatestOdometry();
  updateLocalTrajTimeFreeze();

  LocalTrajData *info = &planner_manager_->local_data_;
  auto map = planner_manager_->grid_map_;

  // Only an executing trajectory needs predictive collision monitoring.
  // REPLAN_TRAJ still executes the previous trajectory until replacement.
  // In EMERGENCY_STOP the FSM owns stopping and recovery; replanning here
  // would optimize the stop spline and bypass the measured-velocity gate.
  if ((exec_state_ != EXEC_TRAJ && exec_state_ != REPLAN_TRAJ) ||
      info->start_time_.seconds() < 1e-5)
    return;

  /* ---------- check trajectory ---------- */
  constexpr double time_step = 0.01;
  const double t_cur = std::max(0.0, (node_->now() - info->start_time_).seconds());
  if (t_cur >= info->duration_) return;

  // The nominal collision check follows the turning spline. Projecting a
  // straight stop on every bend can strand a well-tracked robot. Check that
  // segment separately when either body disc departs by two grid cells.
  // Use the same time for both positions, even just after a spline switch.
  const double age = node_->now().seconds() - odom_stamp_ns_ * 1e-9;
  const double speed = odom_vel_.head<2>().norm();
  if (odom_stamp_ns_ > 0 && age >= 0.0 && age <= 0.2 && speed > 0.1) {
    Eigen::Vector3d actual = odom_pos_;
    actual.head<2>() += age * odom_vel_.head<2>();
    const Eigen::Vector3d ref = info->position_traj_.evaluateDeBoorT(t_cur);
    // Match the two-disc collision model. A turning robot can have a
    // small centre error while its front or rear has already left the path.
    const double yaw = getOdomYaw();
    const double ref_yaw = collisionTangentYaw(info->velocity_traj_.evaluateDeBoorT(t_cur), yaw);
    const Eigen::Vector2d delta = (actual - ref).head<2>();
    const Eigen::Vector2d shift = self_double_cylinder_offset_ *
        Eigen::Vector2d(std::cos(yaw) - std::cos(ref_yaw), std::sin(yaw) - std::sin(ref_yaw));
    const double error = std::max((delta + shift).norm(), (delta - shift).norm());
    if (error > 2.0 * map->getResolution()) {
      const double braking = speed / (2.0 * planner_manager_->pp_.max_acc_);
      const double horizon = std::min(0.5 * emergency_time_, 0.05 + braking);
      for (double t = 0.0; t <= horizon; t += time_step) {
        Eigen::Vector3d predicted = actual;
        predicted.head<2>() += t * odom_vel_.head<2>();
        if (map->getInflateOccupancy(predicted, getOdomYaw())) {
          RCLCPP_WARN(node_->get_logger(),
                      "Measured motion approaches occupancy in %.3f s, body disc tracking error %.3f m",
                      t, error);
          changeFSMExecState(EMERGENCY_STOP, "TRACKING");
          return;
        }
      }
    }
  }

  const int samples = std::max(1, static_cast<int>(
      std::ceil((info->duration_ - t_cur) / time_step)));
  for (int sample = 0; sample <= samples; ++sample) {
    const double t = t_cur + (info->duration_ - t_cur) * sample / samples;
    Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
    const double yaw = collisionTangentYaw(info->velocity_traj_.evaluateDeBoorT(t), getOdomYaw());
    if (map->getInflateOccupancy(pos, yaw)) {
      map->reportCollisionChange(pos, yaw, t - t_cur);
      if (planFromCurrentTraj()) // Make a chance
      {
        changeFSMExecState(EXEC_TRAJ, "SAFETY");
        return;
      } else {
        // Replanning is synchronous, but execution continues while it runs.
        // Re-evaluate the collision deadline on the trajectory clock after
        // the failed solve instead of reusing its pre-solve remaining time.
        const double elapsed_after_solve =
            (node_->now() - info->start_time_).seconds();
        const double remaining = t - elapsed_after_solve;
        if (remaining < emergency_time_)
        {
          RCLCPP_WARN(node_->get_logger(),
                      "Obstacle discovered; stopping now (collision in %.3fs, solve consumed %.3fs)",
                      remaining, elapsed_after_solve - t_cur);
          changeFSMExecState(EMERGENCY_STOP, "SAFETY");
        } else {
          //ROS_WARN("current traj in collision, replan.");
          changeFSMExecState(REPLAN_TRAJ, "SAFETY");
        }
        return;
      }
      break;
    }
  }
}

bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj) {

  const bool replacing = exec_state_ == REPLAN_TRAJ || exec_state_ == EXEC_TRAJ;
  const auto deadline = replacing ? replan_deadline_ : std::chrono::steady_clock::time_point::max();
  if (std::chrono::steady_clock::now() >= deadline)
    return false;
  planner_manager_->setReplanDeadline(deadline);
  getLocalTarget();

  bool plan_success = planner_manager_->reboundReplan(
      start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
      (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj, getOdomYaw());
  have_new_target_ = false;

  cout << "final_plan_success=" << plan_success << endl;

  if (!plan_success && planner_manager_->grid_map_->getInflateOccupancy(odom_pos_, getOdomYaw()))
    planner_manager_->grid_map_->reportCollisionChange(odom_pos_, getOdomYaw(), 0.0);

  if (plan_success) {

    auto info = &planner_manager_->local_data_;

    publishLocalPlan();

    visualization_->displayOptimalTraj(info->position_traj_, 0);
  }

  return plan_success;
}

void SCANReplanFSM::publishLocalPlan(bool hold_position) {
  auto &info = planner_manager_->local_data_;
  auto &spline = info.position_traj_;
  nav_msgs::msg::Path path;
  path.header.frame_id = self_inflation_frame_id_;
  path.header.stamp = info.start_time_;
  const double duration = spline.getTimeSum();
  const int steps = std::max(1, static_cast<int>(std::ceil(duration / 0.01)));
  for (int i = 0; i <= steps; ++i) {
    const double t = duration * i / steps;
    const auto point = spline.evaluateDeBoorT(t);
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.header.stamp = info.start_time_ + rclcpp::Duration::from_seconds(t);
    pose.pose.position.x = point.x();
    pose.pose.position.y = point.y();
    pose.pose.position.z = point.z();
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  nav_interfaces::msg::NavPlan output;
  output.task_id = task_.id();
  output.representation = nav_interfaces::msg::NavPlan::BSPLINE;
  output.hold_position = hold_position;
  output.path = std::move(path);
  output.degree = 3;
  const auto points = spline.getControlPoint();
  const auto knots = spline.getKnot();
  for (int i = 0; i < points.cols(); ++i) {
    geometry_msgs::msg::Point point;
    point.x = points(0, i);
    point.y = points(1, i);
    point.z = points(2, i);
    output.control_points.push_back(point);
  }
  output.knots.assign(knots.data(), knots.data() + knots.size());
  local_plan_pub_->publish(output);
}

bool SCANReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos) {

  planner_manager_->EmergencyStop(stop_pos);

  // The task manager has already braked and invalidated a terminal task.
  // Only recoverable stops carry a hold trajectory for the active task.
  if (!need_hover_stop_)
    publishLocalPlan(true);

  return true;
}

void SCANReplanFSM::getLocalTarget() {
  const double max_vel = planner_manager_->pp_.max_vel_;
  const double max_acc = planner_manager_->pp_.max_acc_;
  const double duration = reference_->global_data_.global_duration_;
  double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
  t_step = std::max(t_step, 0.01);

  double t_proj = 0.0;
  double min_dist_to_start = 9999.0;
  for (double t = 0.0; t < duration; t += t_step) {
    Eigen::Vector3d pos_t = reference_->global_data_.getPosition(t);
    double dist_to_start = (pos_t - start_pt_).norm();
    if (dist_to_start < min_dist_to_start) {
      min_dist_to_start = dist_to_start;
      t_proj = t;
    }
  }

  double target_t = duration;
  double total_dist = 0.0;
  bool target_found = false;
  Eigen::Vector3d prev_pos = reference_->global_data_.getPosition(t_proj);
  local_target_pt_ = end_pt_;

  for (double t = t_proj; t < duration; t += t_step) {
    Eigen::Vector3d pos_t = reference_->global_data_.getPosition(t);
    total_dist += (pos_t - prev_pos).norm();
    if (total_dist >= planning_horizon_) {
      local_target_pt_ = pos_t;
      target_t = t;
      target_found = true;
      break;
    }
    prev_pos = pos_t;
  }
  reference_->global_data_.last_progress_time_ = target_found ? target_t : duration;

  auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
    return planner_manager_->grid_map_->getInflateOccupancy(pt,
                                                            estimateYawFromSegment(odom_pos_, pt));
  };

  if (targetOccupancy(local_target_pt_) != 0) {
    bool found_free_target = false;
    double adjusted_t = target_t;

    for (double dt = 0.0; dt <= reference_->global_data_.global_duration_; dt += t_step) {
      double t_forward = target_t + dt;
      if (t_forward <= reference_->global_data_.global_duration_) {
        Eigen::Vector3d pt = reference_->global_data_.getPosition(t_forward);
        if (targetOccupancy(pt) == 0) {
          local_target_pt_ = pt;
          adjusted_t = t_forward;
          found_free_target = true;
          break;
        }
      }

      double t_backward = target_t - dt;
      if (t_backward >= std::max(0.0, t_proj)) {
        Eigen::Vector3d pt = reference_->global_data_.getPosition(t_backward);
        if (targetOccupancy(pt) == 0) {
          local_target_pt_ = pt;
          adjusted_t = t_backward;
          found_free_target = true;
          break;
        }
      }
    }

    if (found_free_target) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "Local target in collision, adjusted to a nearby collision-free point.");
      target_t = adjusted_t;
    } else {
      RCLCPP_WARN_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 1000,
          "Local target in collision and no nearby collision-free target was found.");
    }
  }

  if ((end_pt_ - local_target_pt_).norm() < (max_vel * max_vel) / (2 * max_acc)) {
    // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
    // cout << "A" << endl;
    local_target_vel_ = Eigen::Vector3d::Zero();
  } else {
    local_target_vel_ = reference_->global_data_.getVelocity(target_t);
    if (local_target_vel_.norm() > max_vel)
      local_target_vel_ = local_target_vel_.normalized() * max_vel;
    // cout << "AA" << endl;
  }
}

} // namespace scan_planner
