// Copyright (c) 2026 Yiliang Zhou
// Standard IMU-origin odometry from the native LiDAR-origin fused estimate.
#include <Eigen/Geometry>
#include <deque>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core.hpp>
#include <optional>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_ros/transform_broadcaster.h>

class OdomImu final : public rclcpp::Node {
  using Odom = nav_msgs::msg::Odometry;
  Eigen::Matrix3d r_li_;
  Eigen::Vector3d t_li_;
  std::string frame_, global_frame_;
  Eigen::Isometry3d alignment_ = Eigen::Isometry3d::Identity();
  Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond last_orientation_ = Eigen::Quaterniond::Identity();
  bool have_pose_ = false, ready_ = false, origin_pending_ = false;
  std::optional<geometry_msgs::msg::PoseWithCovarianceStamped> pending_initial_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_,
      map_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_,
      map_pub_;
  void align(const geometry_msgs::msg::PoseWithCovarianceStamped &msg) {
    if (msg.header.frame_id != global_frame_) {
      RCLCPP_WARN(get_logger(), "Initial pose must use frame %s",
                  global_frame_.c_str());
      return;
    }
    const auto &q = msg.pose.pose.orientation;
    Eigen::Quaterniond desired(q.w, q.x, q.y, q.z);
    const auto &p = msg.pose.pose.position;
    Eigen::Vector3d target(p.x, p.y, p.z);
    if (!target.allFinite() || !desired.coeffs().allFinite() ||
        desired.norm() < 1e-12)
      return;
    if (!have_pose_) {
      pending_initial_ = msg;
      return;
    }
    desired.normalize();
    alignment_.linear() =
        (desired * last_orientation_.conjugate()).toRotationMatrix();
    alignment_.translation() = target - alignment_.linear() * last_position_;
    ready_ = true;
    origin_pending_ = false;
    poses_.clear();
    last_path_stamp_ = -1;
    dirty_ = true;
    RCLCPP_INFO(
        get_logger(),
        "Initial pose aligned mapless odometry and registered clouds to %s",
        global_frame_.c_str());
  }
  void cloud(const sensor_msgs::msg::PointCloud2 &msg, bool map) {
    if (!ready_)
      return;
    auto publisher = map ? map_pub_ : cloud_pub_;
    if (!publisher->get_subscription_count())
      return;
    for (const auto *name : {"x", "y", "z"}) {
      bool valid = false;
      for (const auto &field : msg.fields)
        if (field.name == name &&
            field.datatype == sensor_msgs::msg::PointField::FLOAT32)
          valid = true;
      if (!valid) {
        RCLCPP_ERROR(get_logger(), "Registered cloud requires FLOAT32 XYZ");
        return;
      }
    }
    auto out = msg;
    out.header.frame_id = global_frame_;
    sensor_msgs::PointCloud2Iterator<float> x(out, "x"), y(out, "y"),
        z(out, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const Eigen::Vector3d p = alignment_ * Eigen::Vector3d(*x, *y, *z);
      *x = p.x();
      *y = p.y();
      *z = p.z();
    }
    publisher->publish(out);
  }
  rclcpp::Publisher<Odom>::SharedPtr pub_, cloud_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<Odom>::SharedPtr sub_, cloud_odom_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::deque<geometry_msgs::msg::PoseStamped> poses_;
  std_msgs::msg::Header path_header_;
  int64_t last_path_stamp_ = -1;
  bool dirty_ = false;
  void receive(const Odom::ConstSharedPtr &msg, bool cloud_pose = false) {
    const auto &q = msg->pose.pose.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-12)
      return;
    rotation.normalize();
    const Eigen::Matrix3d r_wl = rotation.toRotationMatrix();
    const auto &p = msg->pose.pose.position;
    const auto &v = msg->twist.twist.linear;
    const auto &w = msg->twist.twist.angular;
    Eigen::Vector3d position = Eigen::Vector3d(p.x, p.y, p.z) + r_wl * t_li_;
    const Eigen::Vector3d angular(w.x, w.y, w.z);
    const Eigen::Vector3d velocity =
        r_li_.transpose() *
        (Eigen::Vector3d(v.x, v.y, v.z) + angular.cross(t_li_));
    const Eigen::Vector3d omega = r_li_.transpose() * angular;
    if (!position.allFinite() || !velocity.allFinite() || !omega.allFinite())
      return;
    Eigen::Quaterniond orientation(r_wl * r_li_);
    if (!cloud_pose) {
      last_position_ = position;
      last_orientation_ = orientation;
      have_pose_ = true;
    }
    if (!cloud_pose && pending_initial_) {
      auto initial = *pending_initial_;
      pending_initial_.reset();
      align(initial);
    }
    if (!cloud_pose && origin_pending_) {
      // Native SLAM starts at the LiDAR origin. Public odometry starts at
      // the first IMU position, with zero heading but gravity kept vertical.
      const Eigen::Matrix3d r = orientation.toRotationMatrix();
      const double yaw = std::atan2(r(1, 0), r(0, 0));
      alignment_.linear() = Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      alignment_.translation() = -alignment_.linear() * position;
      origin_pending_ = false;
      ready_ = true;
      RCLCPP_INFO(get_logger(), "Mapless origin set at first IMU position; initial heading zero, gravity preserved");
    }
    if (!ready_)
      return;
    position = alignment_ * position;
    orientation = Eigen::Quaterniond(alignment_.linear()) * orientation;
    Odom out = *msg;
    out.child_frame_id = frame_;
    out.header.frame_id = global_frame_;
    auto &op = out.pose.pose.position;
    op.x = position.x();
    op.y = position.y();
    op.z = position.z();
    auto &oq = out.pose.pose.orientation;
    oq.x = orientation.x();
    oq.y = orientation.y();
    oq.z = orientation.z();
    oq.w = orientation.w();
    auto &ov = out.twist.twist.linear;
    ov.x = velocity.x();
    ov.y = velocity.y();
    ov.z = velocity.z();
    auto &ow = out.twist.twist.angular;
    ow.x = omega.x();
    ow.y = omega.y();
    ow.z = omega.z();
    // The upstream covariance[0] encodes degeneracy, not covariance.
    out.pose.covariance.fill(0.);
    out.twist.covariance.fill(0.);
    // Scan-matched poses accompany registered clouds, never overwrite live TF.
    if (cloud_pose) {
      cloud_odom_pub_->publish(out);
      return;
    }
    pub_->publish(out);
    geometry_msgs::msg::TransformStamped t;
    t.header = out.header;
    t.child_frame_id = frame_;
    t.transform.translation.x = position.x();
    t.transform.translation.y = position.y();
    t.transform.translation.z = position.z();
    t.transform.rotation = oq;
    tf_->sendTransform(t);
    const int64_t stamp = rclcpp::Time(out.header.stamp).nanoseconds();
    if (last_path_stamp_ >= 0 && stamp < last_path_stamp_) {
      poses_.clear();
      last_path_stamp_ = -1;
    }
    if (last_path_stamp_ < 0 || stamp - last_path_stamp_ >= 99999000LL) {
      geometry_msgs::msg::PoseStamped point;
      point.header = out.header;
      point.pose = out.pose.pose;
      poses_.push_back(point);
      if (poses_.size() > 10000)
        poses_.pop_front();
      path_header_ = out.header;
      last_path_stamp_ = stamp;
      dirty_ = true;
    }
  }

public:
  OdomImu() : Node("odom_imu") {
    const auto filename =
        declare_parameter<std::string>("calibration_file", "");
    frame_ = declare_parameter<std::string>("imu_frame", "imu");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    const auto mode = declare_parameter<std::string>("init_mode", "origin");
    if (mode != "origin" && mode != "rviz")
      throw std::runtime_error("init_mode must be origin or rviz");
    origin_pending_ = mode == "origin";
    ready_ = false;
    initial_sub_ =
        create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "/initialpose", 10,
            [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr
                       m) { align(*m); });
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "cloud_out", rclcpp::SensorDataQoS());
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "map_out", rclcpp::QoS(1).transient_local());
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "cloud_in", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          cloud(*m, false);
        });
    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "map_in", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
          cloud(*m, true);
        });
    cv::FileStorage file(filename, cv::FileStorage::READ);
    if (!file.isOpened())
      throw std::runtime_error("Cannot read calibration file: " + filename);
    cv::Mat rotation, translation, offset;
    file["extrinsicRotation_imu_laser"] >> rotation;
    file["extrinsicTranslation_imu_laser"] >> translation;
    file["imu_laser_rotation_offset"] >> offset;
    if (rotation.rows != 3 || rotation.cols != 3 || translation.total() != 3 ||
        offset.total() != 3)
      throw std::runtime_error("Invalid LiDAR-IMU calibration dimensions");
    rotation.convertTo(rotation, CV_64F);
    translation.convertTo(translation, CV_64F);
    offset.convertTo(offset, CV_64F);
    Eigen::Matrix3d r_il;
    Eigen::Vector3d t_il, rpy;
    for (int i = 0; i < 3; ++i) {
      t_il[i] = translation.ptr<double>()[i];
      rpy[i] = offset.ptr<double>()[i] * std::acos(-1.) / 180.;
      for (int j = 0; j < 3; ++j)
        r_il(i, j) = rotation.at<double>(i, j);
    }
    r_il = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
               .toRotationMatrix() *
           r_il;
    r_li_ = r_il.transpose();
    t_li_ = -r_li_ * t_il;
    if (!r_li_.allFinite() || !t_li_.allFinite())
      throw std::runtime_error("Non-finite LiDAR-IMU calibration");
    pub_ = create_publisher<Odom>("odom_out", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/lio/path", 1);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    sub_ = create_subscription<Odom>(
        "odom_in", 10, [this](Odom::ConstSharedPtr m) { receive(m); });
    cloud_odom_pub_ = create_publisher<Odom>("cloud_odom_out", 10);
    cloud_odom_sub_ = create_subscription<Odom>(
        "cloud_odom_in", 10,
        [this](Odom::ConstSharedPtr m) { receive(m, true); });
    timer_ = rclcpp::create_timer(
        this, get_clock(), rclcpp::Duration::from_seconds(.1), [this] {
          if (!dirty_)
            return;
          if (path_pub_->get_subscription_count()) {
            nav_msgs::msg::Path path;
            path.header = path_header_;
            path.poses.assign(poses_.begin(), poses_.end());
            path_pub_->publish(path);
            dirty_ = false;
          }
        });
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomImu>());
  rclcpp::shutdown();
}
