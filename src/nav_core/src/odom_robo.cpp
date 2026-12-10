// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <Eigen/Geometry>
#include <stdexcept>

class OdomRobo final : public rclcpp::Node {
  using Odom = nav_msgs::msg::Odometry;
  using Matrix6 = Eigen::Matrix<double, 6, 6>;
  using Covariance = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
  std::string parent_, child_;
  Eigen::Vector3d translation_;
  Eigen::Quaterniond offset_;
  Matrix6 twist_j_;
  rclcpp::Publisher<Odom>::SharedPtr pub_;
  rclcpp::Subscription<Odom>::SharedPtr sub_;

  static Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
    Eigen::Matrix3d m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
  }

  void callback(const Odom::ConstSharedPtr &msg) {
    if (!msg->child_frame_id.empty() && msg->child_frame_id != parent_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Localization child frame differs from configured parent");
      return;
    }
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
    if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-12) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid odometry quaternion");
      return;
    }
    rotation.normalize();
    const auto &v = msg->twist.twist.linear;
    const auto &w = msg->twist.twist.angular;
    const Eigen::Vector3d angular(w.x, w.y, w.z);
    const Eigen::Vector3d position = Eigen::Vector3d(p.x, p.y, p.z) + rotation * translation_;
    const Eigen::Vector3d linear =
        offset_.conjugate() * (Eigen::Vector3d(v.x, v.y, v.z) + angular.cross(translation_));
    const Eigen::Vector3d omega = offset_.conjugate() * angular;
    if (!position.allFinite() || !linear.allFinite() || !omega.allFinite()) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Non-finite odometry");
      return;
    }
    Odom out = *msg;
    out.child_frame_id = child_;
    auto &op = out.pose.pose.position;
    op.x = position.x();
    op.y = position.y();
    op.z = position.z();
    const Eigen::Quaterniond orientation = rotation * offset_;
    auto &oq = out.pose.pose.orientation;
    oq.x = orientation.x();
    oq.y = orientation.y();
    oq.z = orientation.z();
    oq.w = orientation.w();
    auto &ov = out.twist.twist.linear;
    ov.x = linear.x();
    ov.y = linear.y();
    ov.z = linear.z();
    auto &ow = out.twist.twist.angular;
    ow.x = omega.x();
    ow.y = omega.y();
    ow.z = omega.z();
    // Pose covariance is in fixed/world axes; twist covariance is in child axes.
    Matrix6 pose_j = Matrix6::Identity();
    pose_j.block<3, 3>(0, 3) = -skew(rotation * translation_);
    Eigen::Map<Covariance>(out.pose.covariance.data()) =
        pose_j * Eigen::Map<const Covariance>(msg->pose.covariance.data()) * pose_j.transpose();
    Eigen::Map<Covariance>(out.twist.covariance.data()) =
        twist_j_ * Eigen::Map<const Covariance>(msg->twist.covariance.data()) *
        twist_j_.transpose();
    pub_->publish(out);
  }

public:
  OdomRobo() : Node("odom_robo") {
    parent_ = declare_parameter<std::string>("frame_id", "imu");
    child_ = declare_parameter<std::string>("child_frame_id", "base_link");
    const auto t = declare_parameter<std::vector<double>>("translation", {0., 0., 0.});
    const auto r = declare_parameter<std::vector<double>>("rotation_rpy", {0., 0., 0.});
    if (t.size() != 3 || r.size() != 3)
      throw std::invalid_argument("Extrinsic translation and rotation_rpy require three values");
    translation_ = Eigen::Vector3d(t[0], t[1], t[2]);
    offset_ = Eigen::AngleAxisd(r[2], Eigen::Vector3d::UnitZ()) *
              Eigen::AngleAxisd(r[1], Eigen::Vector3d::UnitY()) *
              Eigen::AngleAxisd(r[0], Eigen::Vector3d::UnitX());
    if (!translation_.allFinite() || !offset_.coeffs().allFinite())
      throw std::invalid_argument("Non-finite extrinsic");
    const Eigen::Matrix3d e = offset_.toRotationMatrix().transpose();
    twist_j_ = Matrix6::Zero();
    twist_j_.block<3, 3>(0, 0) = e;
    twist_j_.block<3, 3>(0, 3) = -e * skew(translation_);
    twist_j_.block<3, 3>(3, 3) = e;
    pub_ = create_publisher<Odom>("robot_odom", rclcpp::SensorDataQoS());
    sub_ = create_subscription<Odom>("localization_odom", rclcpp::SensorDataQoS(),
                                     std::bind(&OdomRobo::callback, this, std::placeholders::_1));
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomRobo>());
  rclcpp::shutdown();
}
