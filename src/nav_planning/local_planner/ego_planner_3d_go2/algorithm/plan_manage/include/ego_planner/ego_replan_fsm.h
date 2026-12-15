#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/bool.hpp>
#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <deque>
#include <optional>
#include <utility>
#include <iostream>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "ego_planner_3d_go2/msg/bspline.hpp"
#include "ego_planner_3d_go2/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "ego_planner_3d_go2/msg/data_disp.hpp"
#include "ego_planner/planner_manager.h"
#include "traj_utils/planning_visualization.h"

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
  {
    rclcpp::Subscription<nav_interfaces::msg::NavPlanStatus>::SharedPtr completed_sub_;
    std_msgs::msg::Header active_plan_header_;
    bool plan_identity_valid_ = false, controller_completed_ = false;
    bool final_execution_pending_ = false;
    void reportExecutionCompletion();
    rclcpp::Publisher<nav_interfaces::msg::NavPlan>::SharedPtr nav_plan_pub_;
    nav_interfaces::TaskGate task_;
    rclcpp::Publisher<nav_interfaces::msg::NavStatus>::SharedPtr nav_state_pub_;
    rclcpp::Subscription<nav_interfaces::msg::NavStop>::SharedPtr nav_stop_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr execution_frozen_sub_;
    bool execution_frozen_{false};
    bool active_plan_is_hold_{false};
    rclcpp::Time last_execution_update_{0, 0, RCL_ROS_TIME};
    rclcpp::Time odom_stamp_{0, 0, RCL_ROS_TIME};
    std::deque<std::pair<rclcpp::Time, Eigen::Vector3d>> execution_references_;
    void recordReference(const rclcpp::Time &now, const Eigen::Vector3d &position);
    std::optional<Eigen::Vector3d> referenceAtOdometryStamp() const;
    std::string nav_frame_;
    rclcpp::Subscription<nav_interfaces::msg::NavPlan>::SharedPtr reference_sub_;
    void activateGlobalReference(const Eigen::Vector3d &next_wp);
    void publishNavPlan(const ego_planner_3d_go2::msg::Bspline& bspline, bool hold = false);


  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    ego_planner_3d_go2::msg::DataDisp data_disp_;
    ego_planner_3d_go2::msg::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_, wp_id_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    double max_tracking_error_;
    double generation_retry_seconds_;
    rclcpp::Time generation_start_;
    void retryGeneration();
    void failTask(const std::string &reason);
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;

    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> wps_;
    int current_wp_;

    bool flag_escape_emergency_{false};

    /* ROS utils */
    rclcpp::Node::SharedPtr node_;
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<ego_planner_3d_go2::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
    rclcpp::Subscription<ego_planner_3d_go2::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;

    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr new_pub_;
    rclcpp::Publisher<ego_planner_3d_go2::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<ego_planner_3d_go2::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<ego_planner_3d_go2::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
    rclcpp::Publisher<ego_planner_3d_go2::msg::Bspline>::SharedPtr broadcast_bspline_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp);
    void getLocalTarget();

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg);
    void swarmTrajsCallback(const std::shared_ptr<const ego_planner_3d_go2::msg::MultiBsplines> &msg);
    void BroadcastBsplineCallback(const std::shared_ptr<const ego_planner_3d_go2::msg::Bspline> &msg);

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub);

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
    }

    void init(rclcpp::Node::SharedPtr &node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
