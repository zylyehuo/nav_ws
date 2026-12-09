#include "resume_support.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <unistd.h>
#include <Eigen/Eigenvalues>
#include <pcl/io/pcd_io.h>
#include <yaml-cpp/yaml.h>

namespace fastlio
{
namespace
{
double stamp(const builtin_interfaces::msg::Time &t) { return t.sec + t.nanosec * 1e-9; }
Eigen::Vector3d vec(const geometry_msgs::msg::Vector3 &v) { return {v.x, v.y, v.z}; }
Eigen::Quaterniond rotation(const geometry_msgs::msg::Quaternion &q) { return {q.w,q.x,q.y,q.z}; }
PoseCovariance covariance(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
  return Eigen::Map<const Eigen::Matrix<double,6,6,Eigen::RowMajor>>(msg.pose.covariance.data());
}
std::string fingerprint(const MapArchive::Cloud &cloud)
{
  uint64_t hash = 14695981039346656037ULL;
  for (const auto &p : cloud) {
    const float values[] = {p.x,p.y,p.z,p.intensity};
    const auto *bytes = reinterpret_cast<const unsigned char *>(values);
    for (size_t i=0; i<sizeof(values); ++i) {
      hash ^= bytes[i];
      hash *= 1099511628211ULL;
    }
  }
  return std::to_string(hash);
}

void clear_saved_pose(MapMetadata &metadata)
{
  metadata.has_saved_pose = false;
  metadata.saved_rotation.setIdentity();
  metadata.saved_position.setZero();
  metadata.saved_pose_time = 0;
}

void validate_saved_pose(const MapMetadata &metadata)
{
  if (!metadata.has_saved_pose) return;
  if (!std::isfinite(metadata.saved_pose_time) || metadata.saved_pose_time < 0)
    throw std::runtime_error("Invalid saved map pose: timestamp must be finite and nonnegative");
  if (!metadata.saved_position.allFinite())
    throw std::runtime_error("Invalid saved map pose: position is not finite");
  const auto &r = metadata.saved_rotation;
  if (!r.allFinite() || !(r.transpose() * r).isApprox(Eigen::Matrix3d::Identity(), 1e-6) ||
      std::abs(r.determinant() - 1.0) > 1e-6)
    throw std::runtime_error("Invalid saved map pose: orientation must be a proper rotation");
}

void read_saved_pose(const YAML::Node &pose, MapMetadata &metadata)
{
  if (!pose.IsDefined()) return;  // Maps saved before pose persistence remain usable.
  try {
    if (!pose.IsMap() || pose["frame_id"].as<std::string>() != map_frame ||
        pose["child_frame_id"].as<std::string>() != "body")
      throw std::runtime_error("Invalid saved map pose: expected map <- body frames");
    const auto p = pose["position"].as<std::vector<double>>();
    const auto q = pose["orientation_xyzw"].as<std::vector<double>>();
    if (p.size() != 3 || q.size() != 4)
      throw std::runtime_error("Invalid saved map pose: position/orientation dimensions");
    const Eigen::Quaterniond orientation(q[3], q[0], q[1], q[2]);
    if (!orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1.0) > 1e-6)
      throw std::runtime_error("Invalid saved map pose: orientation must be a unit quaternion");
    metadata.saved_position = Eigen::Map<const Eigen::Vector3d>(p.data());
    metadata.saved_rotation = orientation.normalized().toRotationMatrix();
    metadata.saved_pose_time = pose["timestamp"].as<double>();
    metadata.has_saved_pose = true;
    validate_saved_pose(metadata);
  } catch (const YAML::Exception &error) {
    throw std::runtime_error(std::string("Invalid saved map pose: ") + error.what());
  }
}
}

std::string validate_pose(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
  if (msg.header.frame_id != map_frame) return std::string("header.frame_id must be ") + map_frame;
  if (msg.header.stamp.sec < 0 || msg.header.stamp.nanosec >= 1000000000 || stamp(msg.header.stamp) <= 0)
    return "a valid nonzero sensor-time stamp is required";
  const auto &p = msg.pose.pose.position;
  if (!Eigen::Vector3d(p.x,p.y,p.z).allFinite()) return "position is not finite";
  const auto q = rotation(msg.pose.pose.orientation);
  if (!q.coeffs().allFinite() || std::abs(q.norm() - 1.0) > 0.01)
    return "orientation must be a unit quaternion";
  const auto c = covariance(msg);
  if (!c.allFinite() || !c.isApprox(c.transpose(), 1e-6)) return "invalid covariance";
  if (Eigen::SelfAdjointEigenSolver<PoseCovariance>(c).eigenvalues().minCoeff() < -1e-9)
    return "covariance is not positive semidefinite";
  return {};
}

PoseCovariance filter_pose_covariance(const geometry_msgs::msg::PoseWithCovarianceStamped &msg)
{
  PoseCovariance transform = PoseCovariance::Identity();
  transform.bottomRightCorner<3,3>() = rotation(msg.pose.pose.orientation).normalized().toRotationMatrix().transpose();
  PoseCovariance result = transform * covariance(msg) * transform.transpose();
  if (result.isZero()) {
    result.topLeftCorner<3,3>().diagonal().setConstant(0.01);
    result.bottomRightCorner<3,3>().diagonal().setConstant(0.001);
  }
  result.diagonal().array() += 1e-6;
  return result;
}

bool stationary_window(const std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> &samples,
                       double duration, double max_gyro, double max_accel_variation,
                       std::string *reason)
{
  if (reason) reason->clear();
  const auto reject = [reason](const std::string &message) {
    if (reason) *reason = message;
    return false;
  };
  if (samples.size() < 10)
    return reject("only " + std::to_string(samples.size()) + " IMU samples (need at least 10)");
  const double span = stamp(samples.back()->header.stamp) - stamp(samples.front()->header.stamp);
  if (span < duration)
    return reject("IMU window " + std::to_string(span) + " s < required " + std::to_string(duration) + " s");
  Eigen::Vector3d mean = Eigen::Vector3d::Zero();
  double previous = stamp(samples.front()->header.stamp);
  for (const auto &imu : samples) {
    const auto a = vec(imu->linear_acceleration), w = vec(imu->angular_velocity);
    const double t = stamp(imu->header.stamp);
    if (!a.allFinite() || !w.allFinite()) return reject("IMU contains non-finite values");
    if (w.norm() > max_gyro)
      return reject("angular velocity " + std::to_string(w.norm()) + " rad/s > limit " + std::to_string(max_gyro));
    if (t < previous) return reject("IMU timestamps went backwards");
    if (t - previous > 0.05)
      return reject("IMU gap " + std::to_string(t - previous) + " s > limit 0.05 s");
    mean += a;
    previous = t;
  }
  mean /= samples.size();
  if (mean.norm() < 0.1) return reject("mean acceleration is too small to initialize gravity");
  for (const auto &imu : samples) {
    const double variation = (vec(imu->linear_acceleration) - mean).norm() / mean.norm();
    if (variation > max_accel_variation)
      return reject("acceleration variation " + std::to_string(100 * variation) + "% > limit " +
                    std::to_string(100 * max_accel_variation) + "%");
  }
  return true;
}

MapArchive::MapArchive(double resolution) : resolution_(resolution)
{
  if (!std::isfinite(resolution) || resolution <= 0) throw std::runtime_error("filter_size_map must be positive");
}

size_t MapArchive::KeyHash::operator()(const std::array<int64_t,3> &key) const
{
  size_t h = 0;
  for (auto x : key) h ^= std::hash<int64_t>{}(x) + 0x9e3779b9 + (h << 6) + (h >> 2);
  return h;
}

void MapArchive::add(float x, float y, float z, float intensity)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return;
  const Eigen::Vector3d scaled = Eigen::Vector3d(x,y,z) / resolution_;
  if (scaled.cwiseAbs().maxCoeff() > 1e15) return;
  const std::array<int64_t,3> key{{static_cast<int64_t>(std::floor(scaled.x())),
    static_cast<int64_t>(std::floor(scaled.y())), static_cast<int64_t>(std::floor(scaled.z()))}};
  auto inserted = voxels_.emplace(key, cloud_.size());
  pcl::PointXYZI point{};
  point.x=x; point.y=y; point.z=z; point.intensity=std::isfinite(intensity) ? intensity : 0;
  if (inserted.second) cloud_.push_back(point);
  else {
    auto &old = cloud_[inserted.first->second];
    const Eigen::Vector3f center((key[0]+0.5)*resolution_, (key[1]+0.5)*resolution_, (key[2]+0.5)*resolution_);
    if ((point.getVector3fMap()-center).squaredNorm() < (old.getVector3fMap()-center).squaredNorm()) old=point;
  }
}

bool MapArchive::load(const std::string &filename, MapMetadata &metadata)
{
  // A reused output object must never retain a pose from another map, including
  // when the new map is legacy or fails validation.
  clear_saved_pose(metadata);
  MapMetadata loaded_metadata = metadata;
  pcl::PCLPointCloud2 blob;
  if (filename.empty() || pcl::io::loadPCDFile(filename, blob) < 0) throw std::runtime_error("Cannot load resume PCD: " + filename);
  for (const auto name : {"x","y","z"}) {
    bool found=false;
    for (const auto &field : blob.fields) if (field.name == name && field.datatype == pcl::PCLPointField::FLOAT32) found=true;
    if (!found) throw std::runtime_error("Resume PCD requires float32 x/y/z fields");
  }
  Cloud loaded;
  pcl::fromPCLPointCloud2(blob, loaded);
  const bool has_metadata = static_cast<bool>(std::ifstream(filename + ".yaml"));
  if (has_metadata) {
    const auto data = YAML::LoadFile(filename + ".yaml");
    // The frame rename preserves coordinates in previously saved maps.
    const auto frame = data["frame_id"].as<std::string>();
    if (data["version"].as<int>() != 1 || (frame != map_frame && frame != "camera_init") ||
        data["body_frame"].as<std::string>() != "body" || data["pcd_fingerprint"].as<std::string>() != fingerprint(loaded))
      throw std::runtime_error("Map metadata frame/version/fingerprint mismatch");
    const auto r=data["extrinsic_R"].as<std::vector<double>>(), t=data["extrinsic_T"].as<std::vector<double>>(), g=data["gravity"].as<std::vector<double>>();
    if (r.size()!=9 || t.size()!=3 || g.size()!=3) throw std::runtime_error("Invalid map metadata dimensions");
    loaded_metadata.extrinsic_R = Eigen::Map<const Eigen::Matrix<double,3,3,Eigen::RowMajor>>(r.data());
    loaded_metadata.extrinsic_T = Eigen::Map<const Eigen::Vector3d>(t.data());
    loaded_metadata.gravity = Eigen::Map<const Eigen::Vector3d>(g.data());
    if (!loaded_metadata.extrinsic_R.allFinite() || !loaded_metadata.extrinsic_T.allFinite() || !loaded_metadata.gravity.allFinite() ||
        std::abs(loaded_metadata.gravity.norm()-9.809)>0.1) throw std::runtime_error("Invalid map metadata values");
    read_saved_pose(data["saved_pose"], loaded_metadata);
  }
  for (const auto &p : loaded) add(p.x,p.y,p.z,p.intensity);
  if (cloud_.size() < 100) throw std::runtime_error("Resume map has fewer than 100 valid voxels");
  metadata = loaded_metadata;
  return has_metadata;
}

void MapArchive::save(const std::string &filename, const MapMetadata &metadata) const
{
  if (filename.empty() || cloud_.empty()) throw std::runtime_error("Map path or map is empty");
  validate_saved_pose(metadata);
  const std::string temp = filename + ".tmp." + std::to_string(getpid());
  try {
    if (pcl::io::savePCDFileBinary(temp, cloud_) < 0) throw std::runtime_error("PCD write failed");
    YAML::Node data;
    data["version"]=1; data["frame_id"]=map_frame; data["body_frame"]="body";
    data["voxel_size"]=resolution_; data["pcd_fingerprint"]=fingerprint(cloud_);
    for (int row=0; row<3; ++row) {
      data["extrinsic_T"].push_back(metadata.extrinsic_T[row]);
      data["gravity"].push_back(metadata.gravity[row]);
      for (int col=0; col<3; ++col) data["extrinsic_R"].push_back(metadata.extrinsic_R(row,col));
    }
    if (metadata.has_saved_pose) {
      auto pose = data["saved_pose"];
      pose["frame_id"] = map_frame;
      pose["child_frame_id"] = "body";
      pose["timestamp"] = metadata.saved_pose_time;
      for (int i=0; i<3; ++i) pose["position"].push_back(metadata.saved_position[i]);
      const Eigen::Quaterniond orientation = Eigen::Quaterniond(metadata.saved_rotation).normalized();
      for (int i=0; i<4; ++i) pose["orientation_xyzw"].push_back(orientation.coeffs()[i]);
    }
    std::ofstream out(temp + ".yaml");
    out << data << '\n'; out.close();
    if (!out) throw std::runtime_error("Map metadata write failed");
    // Each file is replaced atomically. The fingerprint rejects a mismatched pair after interruption.
    if (std::rename((temp+".yaml").c_str(), (filename+".yaml").c_str()) != 0 ||
        std::rename(temp.c_str(), filename.c_str()) != 0) throw std::runtime_error("Map file rename failed");
  } catch (...) {
    std::remove(temp.c_str()); std::remove((temp+".yaml").c_str()); throw;
  }
}
}  // namespace fastlio
