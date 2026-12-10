// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
// Task state, plan routing and command arbitration; no planner-specific logic.
#include <algorithm>
#include <cmath>
#include <chrono>
#include <nav_interfaces/msg/nav_goal.hpp>
#include <nav_interfaces/msg/nav_plan_status.hpp>
#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <map>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <optional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <set>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

class TaskManager final : public rclcpp::Node {
  using Plan = nav_interfaces::msg::NavPlan;
  using Pose = geometry_msgs::msg::PoseStamped;
  using Twist = geometry_msgs::msg::Twist;
  using Odom = nav_msgs::msg::Odometry;
  using Path = nav_msgs::msg::Path;
  using Marker = visualization_msgs::msg::Marker;
  using String = std_msgs::msg::String;
  using Goal = nav_interfaces::msg::NavGoal;
  using Stop = nav_interfaces::msg::NavStop;
  using Status = nav_interfaces::msg::NavStatus;
  // Opaque identity, not sensor/trajectory time; remains increasing across node restarts.
  uint64_t task_id_ =
      static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());
  bool emergency_stop_ = false, paused_ = false;
  bool global_, local_, optimize_, hold_ = false;
  std::string frame_, base_, source_, state_ = "WAITING", published_state_;
  double tolerance_, last_odom_ = -1e9, last_cmd_ = -1e9;
  int dimensions_;
  std::optional<Pose> goal_;
  std::optional<Plan> plan_;
  std::optional<Plan> pending_global_plan_;
  std::optional<std_msgs::msg::Header> execution_header_;
  std::optional<Odom> odom_;
  bool trajectory_finished_ = false, settle_inside_ = false;
  bool retried_arrival_ = false;
  std::optional<geometry_msgs::msg::Point> settle_position_;
  double settle_stamp_ = 0.;
  Twist command_;
  rclcpp::Publisher<String>::SharedPtr state_pub_;
  rclcpp::Publisher<Stop>::SharedPtr stop_pub_;
  rclcpp::Publisher<Goal>::SharedPtr global_goal_pub_;
  rclcpp::Publisher<Plan>::SharedPtr global_plan_pub_, local_plan_pub_, opt_plan_pub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<Marker>::SharedPtr goal_vis_pub_, points_pub_;
  std::map<std::string, rclcpp::Publisher<Path>::SharedPtr> vis_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr pause_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  double seconds() const { return now().seconds(); }
  bool running() const {
    static const std::set<std::string> states = {"PLANNING", "ACTIVE", "REPLANNING", "BLOCKED",
                                                 "EMERGENCY_STOP"};
    return !emergency_stop_ && states.count(state_);
  }
  static bool finite(const geometry_msgs::msg::Point &p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
  }
  static double distance(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
    return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
  }
  std::string visibleState() const {
    return paused_ && !emergency_stop_ ? "PAUSED" : state_;
  }
  void publishState() {
    String msg;
    msg.data = visibleState();
    if (msg.data != published_state_) {
      published_state_ = msg.data;
      state_pub_->publish(msg);
    }
  }
  void state(const std::string &value) {
    state_ = value;
    publishState();
  }
  void pause(bool enabled) {
    if (paused_ == enabled)
      return;
    paused_ = enabled;
    settle_position_.reset();
    brake();
    publishState();
  }
  void brake() {
    command_ = Twist();
    last_cmd_ = -1e9;
    cmd_pub_->publish(Twist());
  }
  void showGoal() {
    Marker m;
    m.header.frame_id = frame_;
    m.header.stamp = now();
    m.ns = "nav_goal";
    m.id = 0;
    m.type = Marker::SPHERE;
    m.action = goal_ ? Marker::ADD : Marker::DELETE;
    m.pose.orientation.w = 1.;
    if (goal_)
      m.pose.position = goal_->pose.position;
    m.scale.x = m.scale.y = m.scale.z = .25;
    m.color.r = m.color.g = m.color.b = m.color.a = 1.;
    goal_vis_pub_->publish(m);
  }
  void showPoints(const Path &path) {
    Marker m;
    m.header = path.header;
    m.ns = "global_plan_samples";
    m.type = Marker::SPHERE_LIST;
    m.action = path.poses.empty() ? Marker::DELETE : Marker::ADD;
    m.pose.orientation.w = 1.;
    m.scale.x = m.scale.y = m.scale.z = .12;
    m.color.r = m.color.g = m.color.b = m.color.a = 1.;
    double accumulated = 0.;
    const geometry_msgs::msg::Point *previous = nullptr;
    for (const auto &pose : path.poses) {
      const auto &p = pose.pose.position;
      if (previous)
        accumulated += distance(p, *previous);
      if (!previous || accumulated >= .5) {
        m.points.push_back(p);
        accumulated = 0.;
      }
      previous = &p;
    }
    if (!path.poses.empty() && m.points.back() != path.poses.back().pose.position)
      m.points.push_back(path.poses.back().pose.position);
    points_pub_->publish(m);
  }
  void clearDisplay() {
    Path path;
    path.header.frame_id = frame_;
    path.header.stamp = now();
    showPoints(path);
    for (auto &item : vis_)
      item.second->publish(path);
  }
  bool fresh() const {
    const double age = seconds() - last_odom_;
    return odom_ && age >= 0 && age < .5;
  }
  // Use distinct localization samples so odometry and TF pose sources have
  // the same arrival criterion, including when twist is unavailable.
  void checkArrival() {
    if (paused_ || !running() || !fresh() || !goal_) {
      settle_position_.reset();
      return;
    }
    auto position = odom_->pose.pose.position;
    auto target = goal_->pose.position;
    if (dimensions_ == 2)
      target.z = position.z = 0.;
    const double error = distance(position, target);
    const bool inside = error < tolerance_;
    if (!inside && !trajectory_finished_) {
      settle_position_.reset();
      return;
    }
    if (!settle_position_ || inside != settle_inside_ || last_odom_ < settle_stamp_ ||
        distance(position, *settle_position_) > std::min(0.005, tolerance_ * 0.1)) {
      settle_position_ = position;
      settle_stamp_ = last_odom_;
      settle_inside_ = inside;
      return;
    }
    if (last_odom_ - settle_stamp_ < 0.5)
      return;
    halt();
    // Retry an unfinished approach to the requested goal once. A deliberately
    // partial global route cannot certify completion of the original task.
    if (!inside && !retried_arrival_ && plan_ && !plan_->path.poses.empty() &&
        distance(plan_->path.poses.back().pose.position, goal_->pose.position) < tolerance_) {
      Pose request = *goal_;
      request.header.stamp = now();
      RCLCPP_INFO(get_logger(), "Settled %.3f m from goal after trajectory completion; retrying the original goal", error);
      goal(request, true);
      return;
    }
    state(inside ? "SUCCEEDED" : "FAILED");
    RCLCPP_INFO(get_logger(),
                "Settled goal check: %s, odometry stamp %.9f, position=(%.3f, %.3f, %.3f), "
                "error=%.3f m, tolerance=%.3f m",
                state_.c_str(), last_odom_, position.x, position.y, odom_->pose.pose.position.z,
                error, tolerance_);
  }
  void goal(const Pose &msg, bool retry = false) {
    if (emergency_stop_)
      return;
    if (!msg.header.frame_id.empty() && msg.header.frame_id != frame_) {
      RCLCPP_ERROR(get_logger(), "Goal must be in %s", frame_.c_str());
      return;
    }
    if (!finite(msg.pose.position))
      return;
    if (!odom_ || seconds() - last_odom_ > .5) {
      RCLCPP_WARN(get_logger(), "Goal ignored: no fresh odometry");
      return;
    }
    const bool replacing = state_ == "ACTIVE" || state_ == "REPLANNING";
    if (!replacing)
      brake();
    ++task_id_;
    pending_global_plan_.reset();
    goal_ = msg;
    execution_header_.reset();
    retried_arrival_ = retry;
    trajectory_finished_ = false;
    settle_position_.reset();
    Goal request;
    request.task_id = task_id_;
    request.header = msg.header;
    request.header.frame_id = frame_;
    request.pose = msg.pose;
    plan_.reset();
    clearDisplay();
    showGoal();
    state(replacing ? "REPLANNING" : "PLANNING");
    global_goal_pub_->publish(request);
  }
  bool acceptPlan(const Plan &msg) {
    const auto count = msg.path.poses.size();
    bool valid = msg.path.header.frame_id == frame_;
    if (!global_)
      valid = valid && msg.representation == Plan::PATH && count == 1;
    else if (local_)
      valid = valid && count >= 2;  // The local planner consumes sampled reference poses.
    else if (msg.representation == Plan::BSPLINE)
      valid = valid && !msg.control_points.empty();  // Display samples are optional.
    else
      valid = valid && msg.representation == Plan::PATH && count > 0;
    for (const auto &p : msg.path.poses)
      valid = valid && finite(p.pose.position);
    // DDS does not order odometry against /clock. Keep a valid plan pending
    // until the node clock catches up; never execute against future odometry.
    if (valid && odom_ && seconds() < last_odom_) {
      pending_global_plan_ = msg;
      return false;
    }
    if (!valid || !fresh()) {
      RCLCPP_WARN(get_logger(), "Rejected global plan: points=%zu, frame=%s, odometry_age=%.6fs",
                  msg.path.poses.size(), msg.path.header.frame_id.c_str(), seconds() - last_odom_);
      halt();
      state("FAILED");
      return false;
    }
    plan_ = msg;
    // A planner's endpoint is not authority to change the requested task goal.
    // In particular, executing a partial route must not report task success.
    state(local_ ? (state_ == "ACTIVE" || state_ == "REPLANNING" ? "REPLANNING" : "PLANNING")
                 : "ACTIVE");
    if (!local_)
      local_plan_pub_->publish(msg);
    return true;
  }
  void plannerStatus(const Status &msg) {
    if (!local_ || !running() || msg.task_id != task_id_)
      return;
    const auto status = msg.data.substr(0, msg.data.find(':'));
    if (status == "FAILED") {
      halt();
      state("FAILED");
    } else if (status == "PLANNING" || status == "BLOCKED" || status == "EMERGENCY_STOP") {
      brake();
      state(status);
    } else if (status == "REPLANNING" && (state_ == "BLOCKED" || state_ == "EMERGENCY_STOP"))
      return;
    else if (status == "ACTIVE" || status == "REPLANNING")
      state(status);
    else if (status == "PLAN_FINISHED")
      state("ACTIVE");
    else if (status == "TRAJECTORY_FINISHED")
      trajectory_finished_ = true;
  }
  void tick() {
    if (emergency_stop_) {
      brake();
      return;
    }
    const double t = seconds();
    if (buffer_) {
      try {
        const auto transform = buffer_->lookupTransform(frame_, base_, tf2::TimePointZero);
        const double stamp = rclcpp::Time(transform.header.stamp).seconds();
        if (t - stamp >= 0 && t - stamp < .5) {
          Odom o;
          o.header = transform.header;
          o.child_frame_id = base_;
          const auto &p = transform.transform.translation;
          o.pose.pose.position.x = p.x;
          o.pose.pose.position.y = p.y;
          o.pose.pose.position.z = p.z;
          o.pose.pose.orientation = transform.transform.rotation;
          odom_ = o;
          last_odom_ = stamp;
        }
      } catch (const tf2::TransformException &) {
      }
    }
    const bool valid_odom = fresh(), clock_pending = odom_ && t < last_odom_;
    if (!valid_odom && !clock_pending && (state_ == "WAITING" || running())) {
      RCLCPP_WARN(get_logger(),
                  "Localization freshness check failed: age=%.6fs, now=%.6f, "
                  "stamp=%.6f; cancelling active task",
                  t - last_odom_, t, last_odom_);
      halt();
      goal_.reset();
      plan_.reset();
      state("WAITING_LOCALIZATION");
      showGoal();
      clearDisplay();
    } else if (valid_odom && state_ == "WAITING_LOCALIZATION")
      state("WAITING");
    if (valid_odom && running() && pending_global_plan_) {
      auto pending = std::move(*pending_global_plan_);
      pending_global_plan_.reset();
      if (pending.task_id == task_id_)
        acceptPlan(pending);
    }
    if (state_ == "WAITING_LOCALIZATION")
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Waiting for localization input; simulation ground "
                           "truth is not used.");
    checkArrival();
    const bool allowed = state_ == "ACTIVE" || state_ == "REPLANNING" ||
                         (hold_ && (state_ == "PLANNING" || state_ == "EMERGENCY_STOP"));
    cmd_pub_->publish(!paused_ && allowed && valid_odom && t - last_cmd_ >= 0 && t - last_cmd_ < .3 ? command_
                                                                                        : Twist());
  }
  template <class Message, class Callback>
  void subscribe(const std::string &topic, Callback callback,
                 const rclcpp::QoS &qos = rclcpp::QoS(10)) {
    subscriptions_.push_back(create_subscription<Message>(
        topic, qos, [callback](typename Message::ConstSharedPtr m) { callback(*m); }));
  }

public:
  void halt() {
    trajectory_finished_ = false;
    settle_position_.reset();
    brake();
    pending_global_plan_.reset();
    hold_ = false;
    Stop m;
    m.task_id = task_id_;
    m.data = true;
    stop_pub_->publish(m);
  }
  TaskManager() : Node("task_manager") {
    global_ = declare_parameter("use_global_planner", false);
    local_ = declare_parameter("use_local_planner", true);
    optimize_ = declare_parameter("use_plan_optimizer", true);
    base_ = declare_parameter<std::string>("robot_base_frame", "base_link");
    source_ = declare_parameter<std::string>("pose_source", "odom");
    if (source_ != "odom" && source_ != "tf")
      throw std::runtime_error("pose_source must be odom or tf");
    frame_ = declare_parameter<std::string>("frame_id", "map");
    tolerance_ = declare_parameter("goal_tolerance", .2);
    dimensions_ = declare_parameter("goal_dimensions", 3);
    if (dimensions_ != 2 && dimensions_ != 3)
      throw std::runtime_error("goal_dimensions must be 2 or 3");
    if (source_ == "tf") {
      buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
      listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    }
    auto durable = rclcpp::QoS(1).transient_local();
    state_pub_ = create_publisher<String>("nav/state", durable);
    stop_pub_ = create_publisher<Stop>("nav/stop", 10);
    global_goal_pub_ = create_publisher<Goal>("nav/global_goal", 10);
    if (!global_) {
      subscribe<Goal>("nav/global_goal", [this](const Goal &request) {
        if (!running() || request.task_id != task_id_)
          return;
        Plan direct;
        direct.task_id = request.task_id;
        direct.representation = Plan::PATH;
        direct.path.header = request.header;
        Pose destination;
        destination.pose = request.pose;
        destination.header = request.header;
        direct.path.poses.push_back(destination);
        global_plan_pub_->publish(direct);
      });
    }
    if (!global_)
      global_plan_pub_ = create_publisher<Plan>("global_plan", 10);
    if (!local_)
      local_plan_pub_ = create_publisher<Plan>("local_plan", 10);
    if (!optimize_)
      opt_plan_pub_ = create_publisher<Plan>("opt_plan", 10);
    goal_vis_pub_ = create_publisher<Marker>("nav/goal/visualization", durable);
    points_pub_ = create_publisher<Marker>("global_plan/points", durable);
    for (const std::string key : {"global_plan", "local_plan", "opt_plan"}) {
      vis_[key] = create_publisher<Path>(key + "/visualization", durable);
      subscribe<Plan>(key, [this, key](const Plan &m) {
        if (m.task_id != task_id_ || !running())
          return;
        vis_.at(key)->publish(m.path);
        if (key == "global_plan")
          showPoints(m.path);
      });
    }
    cmd_pub_ = create_publisher<Twist>("cmd_vel", 10);
    subscribe<std_msgs::msg::Bool>("pause", [this](const std_msgs::msg::Bool &msg) { pause(msg.data); });
    subscribe<std_msgs::msg::Bool>("emergency_stop", [this](const std_msgs::msg::Bool &msg) {
      if (emergency_stop_ == msg.data)
        return;
      emergency_stop_ = msg.data;
      if (emergency_stop_) {
        halt();
        ++task_id_;
        goal_.reset();
        plan_.reset();
        state("EMERGENCY_STOP");
        showGoal();
        clearDisplay();
      } else {
        brake();
        state(fresh() ? "WAITING" : "WAITING_LOCALIZATION");
      }
    });
    for (const auto *topic : {"goal_pose", "move_base_simple/goal"})
      subscribe<Pose>(topic, [this](const Pose &m) { goal(m); });
    subscribe<Odom>(
        "odom",
        [this](const Odom &m) {
          if (source_ == "odom" && m.header.frame_id == frame_) {
            odom_ = m;
            last_odom_ = rclcpp::Time(m.header.stamp).seconds();
          }
        },
        rclcpp::SensorDataQoS());
    subscribe<Twist>("controller/cmd_vel", [this](const Twist &m) {
      if (paused_ || emergency_stop_)
        return;
      if (std::isfinite(m.linear.x) && std::isfinite(m.linear.y) && std::isfinite(m.angular.z)) {
        command_ = m;
        last_cmd_ = seconds();
      }
    });
    subscribe<Plan>("local_plan", [this](const Plan &m) {
      if (!optimize_ && running() && m.task_id == task_id_)
        opt_plan_pub_->publish(m);
    });
    subscribe<Plan>("opt_plan", [this](const Plan &m) {
      if (!running() || m.task_id != task_id_)
        return;
      if (!local_ && execution_header_ != m.path.header) {
        execution_header_ = m.path.header;
        trajectory_finished_ = false;
      }
      if (m.hold_position != hold_)
        brake();
      hold_ = m.hold_position;
    });
    if (!local_) {
      // With the local stage forwarding, the complete route is one controller plan.
      subscribe<nav_interfaces::msg::NavPlanStatus>("controller/plan_completed", [this](const auto &m) {
        if (running() && !hold_ && m.completed && m.task_id == task_id_ && execution_header_ == m.header)
          trajectory_finished_ = true;
      });
    }
    subscribe<Plan>("global_plan", [this](const Plan &m) {
      if (running() && m.task_id == task_id_)
        acceptPlan(m);
    });
    subscribe<Status>("nav/global_status", [this](const Status &m) {
      if (m.task_id != task_id_)
        return;
      if (global_ && (state_ == "PLANNING" || state_ == "REPLANNING") &&
          m.data.rfind("FAILED", 0) == 0) {
        halt();
        state("FAILED");
      }
    });
    subscribe<Status>("nav/optimizer_status", [this](const Status &m) {
      if (m.task_id != task_id_)
        return;
      if (optimize_ && running() && m.data.rfind("FAILED", 0) == 0) {
        halt();
        state("FAILED");
      }
    });
    subscribe<Status>("nav/planner_state", [this](const Status &m) { plannerStatus(m); });
    pause_service_ = create_service<std_srvs::srv::SetBool>(
        "nav/pause", [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                            std_srvs::srv::SetBool::Response::SharedPtr res) {
          pause(req->data);
          res->success = true;
          res->message = visibleState();
        });
    cancel_service_ = create_service<std_srvs::srv::Trigger>(
        "nav/cancel", [this](const std_srvs::srv::Trigger::Request::SharedPtr,
                             std_srvs::srv::Trigger::Response::SharedPtr res) {
          halt();
          goal_.reset();
          plan_.reset();
          if (!emergency_stop_)
            state("WAITING");
          showGoal();
          clearDisplay();
          res->success = true;
          res->message = "Cancelled";
        });
    timer_ = rclcpp::create_timer(this, get_clock(), rclcpp::Duration::from_seconds(.02),
                                  [this] { tick(); });
    state("WAITING_LOCALIZATION");
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<TaskManager>();
  rclcpp::spin(node);
  if (rclcpp::ok())
    node->halt();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
