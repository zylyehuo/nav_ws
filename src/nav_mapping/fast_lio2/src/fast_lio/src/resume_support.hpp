#pragma once

#include <array>
#include <deque>
#include <string>
#include <unordered_map>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fastlio
{
constexpr const char * map_frame = "map";
using PoseCovariance = Eigen::Matrix<double, 6, 6>;

// Pose covariance uses ROS fixed axes; the filter uses a body-local rotation error.
std::string validate_pose(const geometry_msgs::msg::PoseWithCovarianceStamped &msg);
PoseCovariance filter_pose_covariance(const geometry_msgs::msg::PoseWithCovarianceStamped &msg);
bool stationary_window(const std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> &samples,
                       double duration, double max_gyro, double max_accel_variation,
                       std::string *reason = nullptr);

struct MapMetadata
{
  Eigen::Matrix3d extrinsic_R = Eigen::Matrix3d::Identity();
  Eigen::Vector3d extrinsic_T = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity = Eigen::Vector3d(0, 0, -9.809);
  // Historical map <- body pose at the end of the last integrated lidar scan.
  // This is an initialization seed, not a fresh localization measurement.
  bool has_saved_pose = false;
  Eigen::Matrix3d saved_rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d saved_position = Eigen::Vector3d::Zero();
  double saved_pose_time = 0;
};

// An archive independent of the sliding local ikd-tree and of visualization.
// Keep one measured point per voxel, rather than repeatedly accumulating static scans.
class MapArchive
{
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZI>;
  explicit MapArchive(double resolution);
  void add(float x, float y, float z, float intensity);
  const Cloud &cloud() const { return cloud_; }
  bool load(const std::string &filename, MapMetadata &metadata);
  void save(const std::string &filename, const MapMetadata &metadata) const;

private:
  struct KeyHash {
    size_t operator()(const std::array<int64_t, 3> &key) const;
  };
  double resolution_;
  Cloud cloud_;
  std::unordered_map<std::array<int64_t, 3>, size_t, KeyHash> voxels_;
};
}  // namespace fastlio
