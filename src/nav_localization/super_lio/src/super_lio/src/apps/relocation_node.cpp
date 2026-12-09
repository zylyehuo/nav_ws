
#include <csignal>
#include <cmath>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>  // RViz 2D Pose Estimate

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

void SigHandle(int sig) {
  g_flag_run = false;
}

// ---------------------------------------------------------------
// /initialpose 回调
// RViz "2D Pose Estimate" 发布的话题类型：
//   geometry_msgs/msg/PoseWithCovarianceStamped
// 作用：运行中重新触发重定位（ROSWrapper::set_initial_data 的订阅会在
//       首次初始化成功后被销毁，这里的节点级订阅才是常驻的再触发入口）。
// ---------------------------------------------------------------
void InitPoseCallback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr& msg,
    const std::shared_ptr<SuperLIOReLoc>& lio,
    const rclcpp::Logger& logger)
{
  // 1. 提取平移
  const BASIC::V3 t(
      msg->pose.pose.position.x,
      msg->pose.pose.position.y,
      msg->pose.pose.position.z);

  // 2. 提取旋转（四元数 → 旋转矩阵，直接用 float 四元数）
  const Eigen::Quaternionf q(
      static_cast<float>(msg->pose.pose.orientation.w),
      static_cast<float>(msg->pose.pose.orientation.x),
      static_cast<float>(msg->pose.pose.orientation.y),
      static_cast<float>(msg->pose.pose.orientation.z));

  const BASIC::M3 R = q.normalized().toRotationMatrix();  // 即 Matrix3f

  RCLCPP_INFO_STREAM(logger,
      "[reloc_node] InitPose received: t=[" << t.transpose()
      << "]  yaw=" << std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI << " deg");

  lio->SetInitPose(R, t);
}

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();

  auto lio = std::make_shared<SuperLIOReLoc>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  // ---------------------------------------------------------------
  // 订阅 RViz "2D Pose Estimate" 的 /initialpose
  // 用 lambda 捕获 lio，避免使用全局变量。
  // 该订阅需在 spin 期间保持存活，故声明在 spin 之前。
  // ---------------------------------------------------------------
  auto cb_init_pose = data_wrapper->getSensorCallbackGroup();

  rclcpp::SubscriptionOptions init_pose_sub_opt;
  init_pose_sub_opt.callback_group = cb_init_pose;

  auto init_pose_sub =
    data_wrapper->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", rclcpp::QoS(1),
        [lio, logger = data_wrapper->get_logger()](
            const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          InitPoseCallback(msg, lio, logger);
        },
        init_pose_sub_opt);

  RCLCPP_INFO(data_wrapper->get_logger(),
      "[reloc_node] Subscribing to /initialpose for RViz 2D Pose Estimate.");

  // Queue consumption and ESKF updates share mutable state with imuHandler.
  // Serialize them as in the mapless node; initial ICP/NDT already runs in
  // StartAsyncLocalRefine's worker and does not need a concurrent ESKF callback.
  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio, logger=data_wrapper->get_logger()]() {
      const auto start = std::chrono::steady_clock::now();
      lio->process();
      const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
      if (elapsed > 0.05) RCLCPP_WARN(logger, "Localization processing callback took %.6fs", elapsed);
    },
    data_wrapper->getSensorCallbackGroup()
  );

  rclcpp::spin(data_wrapper);

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
