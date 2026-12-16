#include <rclcpp/create_timer.hpp>

#include <ego_planner/ego_replan_fsm.h>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace ego_planner
{

  void EGOReplanFSM::init(rclcpp::Node::SharedPtr &node)
  {
    node_ = node;
    
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;

    node_->declare_parameter("fsm/flight_type", -1);
    node_->declare_parameter("fsm/thresh_replan_time", -1.0);
    node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
    node_->declare_parameter("fsm/planning_horizon", -1.0);
    node_->declare_parameter("fsm/planning_horizen_time", -1.0);
    node_->declare_parameter("fsm/emergency_time", 1.0);
    node_->declare_parameter("fsm/realworld_experiment", false);
    node_->declare_parameter("fsm/fail_safe", true);
    max_tracking_error_ = node_->declare_parameter("fsm/max_tracking_error", 0.3);
    if (!std::isfinite(max_tracking_error_) || max_tracking_error_ <= 0.)
      throw std::invalid_argument("fsm/max_tracking_error must be finite and positive");

    generation_retry_seconds_ = node_->declare_parameter("fsm/generation_retry_seconds", 0.0);
    if (!std::isfinite(generation_retry_seconds_) || generation_retry_seconds_ < 0.)
      throw std::invalid_argument("fsm/generation_retry_seconds must be finite and nonnegative");

    node_->get_parameter("fsm/flight_type", target_type_);
    node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
    node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
    node_->get_parameter("fsm/planning_horizon", planning_horizen_);
    node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
    node_->get_parameter("fsm/emergency_time", emergency_time_);
    node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
    node_->get_parameter("fsm/fail_safe", enable_fail_safe_);

    have_trigger_ = !flag_realworld_experiment_;

    node_->declare_parameter("fsm/waypoint_num", -1);
    node_->get_parameter("fsm/waypoint_num", waypoint_num_);

    for (int i = 0; i < waypoint_num_; i++)
    {
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

      node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));

    planner_manager_.reset(new EGOPlannerManager);

    planner_manager_->initPlanModules(node_, visualization_);

    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback*/
    exec_timer_ = rclcpp::create_timer(node_, node_->get_clock(), rclcpp::Duration::from_seconds(0.01),
                                           std::bind(&EGOReplanFSM::execFSMCallback, this));

    safety_timer_ = rclcpp::create_timer(node_, node_->get_clock(), rclcpp::Duration::from_seconds(0.05),
                                             std::bind(&EGOReplanFSM::checkCollisionCallback, this));

    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world",
        rclcpp::SensorDataQoS(),
        [this](const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
        {
          this->odometryCallback(msg);
        });
    // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = node_->create_subscription<ego_planner_3d_go2::msg::MultiBsplines>(
          sub_topic_name,
          10,
          [this](const std::shared_ptr<const ego_planner_3d_go2::msg::MultiBsplines> &msg)
          {
            this->swarmTrajsCallback(msg);
          });
    }

    // ros2 中topic名字中不能出现负号，单机id是-1需要处理
    // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    string pub_topic_name;
    if (planner_manager_->pp_.drone_id <= -1)
    {
      RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
      pub_topic_name = string("/drone_") + "single" + string("_planning/swarm_trajs");
    }else
    {
      pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    }
    
    swarm_trajs_pub_ = node_->create_publisher<ego_planner_3d_go2::msg::MultiBsplines>(pub_topic_name, 10);

    broadcast_bspline_pub_ = node_->create_publisher<ego_planner_3d_go2::msg::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = node_->create_subscription<ego_planner_3d_go2::msg::Bspline>(
        "planning/broadcast_bspline_to_planner",
        100,
        [this](const std::shared_ptr<const ego_planner_3d_go2::msg::Bspline> &msg)
        {
          this->BroadcastBsplineCallback(msg);
        });

    nav_frame_=node_->declare_parameter("global_frame",std::string("map"));
    nav_plan_pub_=node_->create_publisher<nav_interfaces::msg::NavPlan>("local_plan",10);
    nav_state_pub_=node_->create_publisher<nav_interfaces::msg::NavStatus>("nav/planner_state",10);
    completed_sub_ = node_->create_subscription<nav_interfaces::msg::NavPlanStatus>(
        "controller/plan_completed", 10,
        [this](nav_interfaces::msg::NavPlanStatus::ConstSharedPtr msg) {
          if (!plan_identity_valid_ || !msg->completed ||
              msg->task_id != task_.id() || msg->header != active_plan_header_) return;
          controller_completed_ = true;
          reportExecutionCompletion();
        });
    last_execution_update_ = node_->now();
    execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "controller/execution_frozen", 10,
        [this](std_msgs::msg::Bool::SharedPtr msg) { execution_frozen_ = msg->data; });
    nav_stop_sub_ = node_->create_subscription<nav_interfaces::msg::NavStop>(
        "nav/stop", 10,
        [this](nav_interfaces::msg::NavStop::SharedPtr msg)
        {
          if (msg->data && task_.cancel(msg->task_id))
          {
            plan_identity_valid_ = false;
            final_execution_pending_ = false;
            controller_completed_ = false;
            have_target_ = false;
            exec_state_ = WAIT_TARGET;
          }
        });
    data_disp_pub_ = node_->create_publisher<ego_planner_3d_go2::msg::DataDisp>("planning/data_display", 100);

    const bool use_reference_path = node_->declare_parameter("use_reference_path", false);
    if (use_reference_path) {
      reference_sub_ = node_->create_subscription<nav_interfaces::msg::NavPlan>(
          "global_plan", 10,
          [this](nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
            if (!have_odom_ || msg->path.header.frame_id != nav_frame_ ||
                msg->path.poses.size() < 2) {
              RCLCPP_WARN(node_->get_logger(), "Reject reference: missing odometry, wrong frame or empty route");
              return;
            }
            std::vector<Eigen::Vector3d> points;
            Eigen::Vector3d previous = odom_pos_;
            for (size_t index = 0; index < msg->path.poses.size(); ++index) {
              const auto &pose = msg->path.poses[index];
              const auto &p = pose.pose.position;
              Eigen::Vector3d point(p.x, p.y, p.z);
              if (!point.allFinite() || (!pose.header.frame_id.empty() &&
                                         pose.header.frame_id != nav_frame_)) {
                RCLCPP_ERROR(node_->get_logger(), "Reject invalid reference geometry");
                return;
              }
              // A route includes its starting pose; the native waypoint
              // generator prepends measured odometry itself. Localization
              // noise must not turn that same start into a millisecond-long
              // extra polynomial segment. Coalesce only the route origin,
              // within this planner's map resolution, never later corners
              // or the final target. A distant route origin is retained.
              if (index == 0 &&
                  (point - odom_pos_).norm() < planner_manager_->grid_map_->getResolution()) {
                continue;
              }
              // Avoid zero-duration polynomial segments at the robot/start.
              if ((point - previous).norm() > 1e-4) {
                points.push_back(point);
                previous = point;
              }
            }
            if (points.empty() || !task_.accept(msg->task_id)) return;
            const bool success = planner_manager_->planGlobalTrajWaypoints(
                odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), points,
                Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
            if (success) {
              init_pt_ = odom_pos_;
              activateGlobalReference(points.back());
            } else {
              RCLCPP_ERROR(node_->get_logger(), "Unable to generate reference trajectory");
            }
          });
    }
    else if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      reference_sub_ = node_->create_subscription<nav_interfaces::msg::NavPlan>(
          "global_plan",
          1,
          [this](nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
            if (msg->path.poses.size() != 1 || msg->path.header.frame_id != nav_frame_)
              return;
            if (!task_.accept(msg->task_id)) return;
            auto pose = std::make_shared<geometry_msgs::msg::PoseStamped>();
            *pose = msg->path.poses.front();
            this->waypointCallback(pose);
          });
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/traj_start_trigger",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->triggerCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 1000)
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

      while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      readGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
  }

  void EGOReplanFSM::readGivenWps()

  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    plan_identity_valid_ = false;
    final_execution_pending_ = false;
    controller_completed_ = false;
    bool success = false;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success) {
      activateGlobalReference(next_wp);
    } else {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::activateGlobalReference(const Eigen::Vector3d &next_wp)
  {
    plan_identity_valid_ = false;
    final_execution_pending_ = false;
    controller_completed_ = false;
    end_pt_ = next_wp;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    have_new_target_ = true;

    /*** FSM状态转换 ***/
    // The goal may arrive after odometry but before the first INIT
    // timer tick. No local spline or ROS-time trajectory epoch exists yet.
    if (exec_state_ == INIT || exec_state_ == WAIT_TARGET)
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    else
    {
      changeFSMExecState(REPLAN_TRAJ, "TRIG");
    }

    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
  }

  void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    have_trigger_ = true;
    cout << "Triggered!" << endl;
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    if (msg->header.frame_id != nav_frame_ || !have_odom_) return;

    cout << "Triggered!" << endl;

    init_pt_ = odom_pos_;

    Eigen::Vector3d end_wp(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);

    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
  {
    odom_stamp_ = rclcpp::Time(msg->header.stamp, node_->get_clock()->get_clock_type());
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    // odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    odom_vel_ = odom_orient_ * odom_vel_; // Standard Odometry twist uses child axes.
    have_odom_ = true;
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const ego_planner_3d_go2::msg::Bspline> &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    // Remote trajectory epochs use the same ROS clock as this node.
    const rclcpp::Time msg_time(msg->start_time, node_->get_clock()->get_clock_type());
    if (abs((node_->now() - msg_time).seconds()) > 0.25)
    {
      // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                   msg->drone_id, (node_->now() - msg_time).seconds());
      return;
    }

    // 路径缓冲区初始化
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    // 计算路径持续时间
    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    // 生成bspline并存储
    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const ego_planner_3d_go2::msg::MultiBsplines> &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    if (!have_odom_)
    {
      RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    // 处理每条路径
    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      // 存储路径控制点和节点
      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      // 计算路径持续时间
      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  // Only bound retries from rest. Keep each native batch intact, and never
  // declare failure while a moving reference is still executable.
  void EGOReplanFSM::retryGeneration()
  {
    if (generation_retry_seconds_ == 0. ||
        (node_->now() - generation_start_).seconds() < generation_retry_seconds_) {
      changeFSMExecState(exec_state_, "FSM");
      return;
    }
    failTask("no trajectory from odometry within generation retry window");
  }

  void EGOReplanFSM::failTask(const std::string &reason)
  {
    have_target_ = false;
    plan_identity_valid_ = false;
    final_execution_pending_ = false;
    controller_completed_ = false;
    exec_state_ = WAIT_TARGET;
    nav_interfaces::msg::NavStatus msg;
    msg.task_id = task_.id();
    msg.data = "FAILED: " + reason;
    nav_state_pub_->publish(msg);
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state != exec_state_ && (new_state == GEN_NEW_TRAJ || new_state == SEQUENTIAL_START))
      generation_start_ = node_->now();
    if (new_state == exec_state_)
      continously_called_times_++;
    else
      continously_called_times_ = 1;

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    if(nav_state_pub_){nav_interfaces::msg::NavStatus msg;
      switch (new_state)
      {
      case EXEC_TRAJ:
        msg.data = "ACTIVE";
        break;
      case REPLAN_TRAJ:
        msg.data = "REPLANNING";
        break;
      case GEN_NEW_TRAJ:
        msg.data = "PLANNING";
        break;
      case EMERGENCY_STOP:
        msg.data = "EMERGENCY_STOP";
        break;
      case WAIT_TARGET:
        msg.data = (pre_s == EXEC_TRAJ ? "PLAN_FINISHED" : "IDLE");
        break;
      default:
        msg.data = "PLANNING";
      }
      msg.task_id = task_.id();
      nav_state_pub_->publish(msg);
      if (new_state == WAIT_TARGET && pre_s == EXEC_TRAJ) {
        final_execution_pending_ = true;
        reportExecutionCompletion();
      }
    }
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  // Match a measured pose to the execution phase of this spline at the sensor
  // stamp. During in-place turns the measurement clock advances while the spline is paused.
  void EGOReplanFSM::recordReference(const rclcpp::Time &now, const Eigen::Vector3d &position)
  {
    if (!execution_references_.empty() && now < execution_references_.back().first)
      execution_references_.clear();
    if (execution_references_.empty() || now > execution_references_.back().first)
      execution_references_.emplace_back(now, position);
    else
      execution_references_.back().second = position;

    // Keep one bracketing interval for delayed odometry. nav_core already
    // stops execution when localization is stale.
    while (execution_references_.size() > 1 && (now - execution_references_[1].first).seconds() > 1.0)
      execution_references_.pop_front();
  }

  std::optional<Eigen::Vector3d> EGOReplanFSM::referenceAtOdometryStamp() const
  {
    if (execution_references_.empty() || odom_stamp_ < execution_references_.front().first ||
        odom_stamp_ > execution_references_.back().first)
      return std::nullopt;

    const auto next = std::lower_bound(execution_references_.begin(), execution_references_.end(), odom_stamp_,
        [](const auto &sample, const rclcpp::Time &stamp) { return sample.first < stamp; });
    if (next->first == odom_stamp_)
      return next->second;
    const auto &prev = *std::prev(next);
    const double fraction = (odom_stamp_ - prev.first).seconds() / (next->first - prev.first).seconds();
    return prev.second + fraction * (next->second - prev.second);
  }

  void EGOReplanFSM::execFSMCallback()
  {
    // The shared Go2 controller pauses reference time while turning in place.
    // Keep the planner's local reference clock on the same execution timeline.
    const auto execution_now = node_->now();
    const double execution_dt = (execution_now - last_execution_update_).seconds();
    last_execution_update_ = execution_now;
    if (execution_frozen_ && !active_plan_is_hold_ && execution_dt > 0 && execution_dt <= 0.2 &&
        planner_manager_->local_data_.start_time_.seconds() > 1e-5)
      planner_manager_->local_data_.start_time_ += rclcpp::Duration::from_seconds(execution_dt);
    exec_timer_->cancel(); // To avoid blockage

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    // A long waypoint fit can queue scans behind this single-threaded
    // callback. Before issuing the first plan, wait for a fresh observation
    // within the existing startup timeout. Never extend an executing plan.
    auto &info = planner_manager_->local_data_;
    std::optional<Eigen::Vector3d> measured_reference;
    const auto &grid = planner_manager_->grid_map_;
    if (have_target_ && !plan_identity_valid_ && (!grid->hasObservation() || grid->cloudExpired()) &&
        (exec_state_ == GEN_NEW_TRAJ || exec_state_ == SEQUENTIAL_START)) {
      if ((execution_now - generation_start_).seconds() > grid->observationTimeout())
        failTask("no initial map observation");
      goto force_return;
    }
    if (have_target_ && grid->cloudExpired()) {
      failTask("point cloud timeout");
      goto force_return;
    }

    // Go2 execution contract: a timed reference is no longer executable after
    // losing the real robot. Upstream's planFromCurrentTraj extrapolates that
    // reference, so feeding it a lost trajectory makes plans walk away from a
    // blocked robot. Stop before reusing upstream's fail-safe transition to
    // GEN_NEW_TRAJ, which seeds planning from measured odometry. A transient
    // tracking error alone does not prove that the navigation goal is infeasible.
    if (have_odom_ && plan_identity_valid_ && !active_plan_is_hold_ &&
        (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ)) {
      const double phase = std::clamp((execution_now - info.start_time_).seconds(), 0.0, info.duration_);
      recordReference(execution_now, info.position_traj_.evaluateDeBoorT(phase));
      measured_reference = referenceAtOdometryStamp();
    }
    if (measured_reference) {
      const auto &reference = *measured_reference;
      const Eigen::Vector3d tracking_error = reference - odom_pos_;
      const double error = tracking_error.norm();
      if (error > max_tracking_error_) {
        RCLCPP_WARN(node_->get_logger(),
            "Execution paused: tracking error %.3f m exceeds %.3f m; "
            "horizontal=%.3f m, vertical=%+.3f m; "
            "reference=[%.3f, %.3f, %.3f], odom=[%.3f, %.3f, %.3f]; stopping before native fail-safe recovery",
            error, max_tracking_error_, tracking_error.head<2>().norm(), tracking_error.z(),
            reference.x(), reference.y(), reference.z(), odom_pos_.x(), odom_pos_.y(), odom_pos_.z());
        callEmergencyStop(odom_pos_);
        // The hold plan was already published; do not publish another on the
        // next EMERGENCY_STOP tick. Keep the requested navigation target.
        flag_escape_emergency_ = false;
        changeFSMExecState(EMERGENCY_STOP, "TRACKING_ERROR");
        goto force_return;
      }
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          bool success = planFromGlobalTraj(10); // zx-todo
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
            retryGeneration();
          }
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {

      bool success = planFromGlobalTraj(10); // zx-todo
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        retryGeneration();
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if ((execution_now - info.start_time_).seconds() >= info.duration_) {
        // An expired spline cannot be used as a warm start. Stop once and
        // reuse the native fail-safe transition back to measured odometry.
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "EXPIRED");
      }
      else if (planFromCurrentTraj(1))
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = std::min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      /* && (end_pt_ - pos).norm() < 0.5 */
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          // Rebound has a soft endpoint. A final local target does not imply
          // that its fitted spline actually reaches the requested waypoint.
          // Wait for the matching controller acknowledgement before seeding
          // the next segment from odometry, within the same navigation task.
          if (target_type_ == TARGET_TYPE::MANUAL_TARGET && plan_identity_valid_) {
            if (!controller_completed_)
              break;
            const double remaining = (end_pt_ - odom_pos_).norm();
            // reboundReplan rejects targets closer than 0.2 m.
            if (remaining >= 0.2) {
              RCLCPP_INFO(node_->get_logger(),
                          "Completed spline leaves %.3f m to waypoint, replanning from odometry",
                          remaining);
              changeFSMExecState(GEN_NEW_TRAJ, "SEGMENT_END");
              goto force_return;
            }
          }
          have_target_ = false;
          have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    // exec_timer_.start();
    if (exec_timer_ && exec_timer_->is_canceled())
    {
      // 取消状态下无需重新创建，可以复用现有计时器
      exec_timer_->reset();
    }
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    // ros::Time time_now = ros::Time::now();
    auto time_now = node_->now();
    // double t_cur = (time_now - info->start_time_).toSec();
    double t_cur = (time_now - info->start_time_).seconds();

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::checkCollisionCallback()
  {

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    
    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    // NavPlan hold_position is a stopped execution state, not a moving spline.
    // Do not warm-start from the stationary placeholder or keep interrupting
    // GEN_NEW_TRAJ with its collision. Native recovery replans from odometry.
    // Sensor validity above remains checked; new moving plans clear this flag.
    if (active_plan_is_hold_)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    // double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_cur = (node_->now() - info->start_time_).seconds();

    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    // double t_cur_global = ros::Time::now().toSec();
    double t_cur_global = node_->now().seconds();

    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.seconds();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f", t - t_cur);

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {

    getLocalTarget();

    bool plan_and_refine_success =
        planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj);
    have_new_target_ = false;

    cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;

      ego_planner_3d_go2::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();

      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      publishNavPlan(bspline);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    auto info = &planner_manager_->local_data_;

    ego_planner_3d_go2::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      // swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
      swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
    }

    broadcast_bspline_pub_->publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    ego_planner_3d_go2::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    publishNavPlan(bspline, true);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_;
         t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape cornor case \"getLocalTarget\"" << endl;
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

} // namespace ego_planner

namespace ego_planner {
  void EGOReplanFSM::publishNavPlan(const ego_planner_3d_go2::msg::Bspline &spline, bool hold)
  {
    nav_interfaces::msg::NavPlan result;
    result.task_id = task_.id();
    result.representation = result.BSPLINE;
    result.degree = spline.order;
    result.hold_position = hold;
    // Odometry can lag several replans. Keep positions (never phases from
    // an old spline) across consecutive moving plans for the same task.
    if (hold || active_plan_is_hold_ || !plan_identity_valid_)
      execution_references_.clear();
    active_plan_is_hold_ = hold;
    result.path.header.frame_id = nav_frame_;
    result.path.header.stamp = spline.start_time;
    result.control_points = spline.pos_pts;
    result.knots = spline.knots;
    Eigen::MatrixXd points(3, spline.pos_pts.size());
    for (size_t i = 0; i < spline.pos_pts.size(); i++)
    {
      points.col(i) << spline.pos_pts[i].x, spline.pos_pts[i].y, spline.pos_pts[i].z;
    }
    UniformBspline curve(points, spline.order, 0.1);
    Eigen::VectorXd knots(spline.knots.size());
    for (size_t i = 0; i < spline.knots.size(); i++)
      knots(i) = spline.knots[i];
    curve.setKnot(knots);
    for (double t = 0; t <= curve.getTimeSum(); t += 0.05)
    {
      auto p = curve.evaluateDeBoorT(t);
      geometry_msgs::msg::PoseStamped pose;
      pose.header = result.path.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = p.z();
      pose.pose.orientation.w = 1;
      result.path.poses.push_back(pose);
    }
    if (!hold)
      recordReference(planner_manager_->local_data_.start_time_, curve.evaluateDeBoorT(0.0));
    active_plan_header_ = result.path.header;
    plan_identity_valid_ = true;
    controller_completed_ = false;
    final_execution_pending_ = false;
    nav_plan_pub_->publish(result);
  }
}

namespace ego_planner
{
  void EGOReplanFSM::reportExecutionCompletion()
  {
    if (!plan_identity_valid_ || !final_execution_pending_ || !controller_completed_)
      return;
    final_execution_pending_ = false;
    nav_interfaces::msg::NavStatus msg;
    msg.data = "TRAJECTORY_FINISHED";
    msg.task_id = task_.id();
    nav_state_pub_->publish(msg);
  }
}
