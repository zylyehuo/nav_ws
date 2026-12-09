#include <gtest/gtest.h>
#include <fstream>
#include <cstdio>
#include <functional>
#include <iterator>
#include <limits>
#include <unistd.h>
#include <yaml-cpp/yaml.h>
#include "resume_support.hpp"

namespace
{
geometry_msgs::msg::PoseWithCovarianceStamped valid_pose()
{
  geometry_msgs::msg::PoseWithCovarianceStamped msg;
  msg.header.frame_id = "map";
  msg.header.stamp.sec = 100;
  msg.pose.pose.orientation.w = 1;
  return msg;
}

TEST(ResumePose, RejectsWrongFrameTimeQuaternionAndCovariance)
{
  auto msg = valid_pose();
  EXPECT_TRUE(fastlio::validate_pose(msg).empty());
  msg.header.frame_id = "odom";
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg.header.frame_id = "camera_init";
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.header.stamp.sec = 0;
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.header.stamp.nanosec = 1000000000;
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.pose.pose.orientation.w = 0;
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.pose.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.pose.covariance[0] = -1;
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
  msg = valid_pose(); msg.pose.covariance[1] = 1;
  EXPECT_FALSE(fastlio::validate_pose(msg).empty());
}

TEST(ResumePose, CovarianceRotatesToBodyErrorAndUnknownIsNotPerfectConfidence)
{
  auto msg = valid_pose();
  EXPECT_GT(fastlio::filter_pose_covariance(msg).diagonal().minCoeff(), 0);
  msg.pose.pose.orientation.w = std::sqrt(0.5);
  msg.pose.pose.orientation.z = std::sqrt(0.5);
  for (int i=0; i<6; ++i) msg.pose.covariance[i*7] = i+1;
  const auto c = fastlio::filter_pose_covariance(msg);
  EXPECT_NEAR(c(3,3), 5, 1e-5);
  EXPECT_NEAR(c(4,4), 4, 1e-5);
  EXPECT_NEAR(c(0,0), 1, 1e-5);
}

TEST(ResumePose, RequiresContinuousStationaryImuWindow)
{
  std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> samples;
  std::string reason;
  EXPECT_FALSE(fastlio::stationary_window(samples, 1.0, 0.1, 0.05, &reason));
  EXPECT_NE(reason.find("samples"), std::string::npos);
  for (int i=0; i<=100; ++i) {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp.sec = 100 + i/100;
    imu->header.stamp.nanosec = (i%100)*10000000;
    imu->linear_acceleration.z = 9.81;
    samples.push_back(imu);
  }
  EXPECT_FALSE(fastlio::stationary_window(samples, 2.0, 0.1, 0.05, &reason));
  EXPECT_NE(reason.find("window"), std::string::npos);
  EXPECT_TRUE(fastlio::stationary_window(samples, 1.0, 0.1, 0.05, &reason));
  EXPECT_TRUE(reason.empty());
  auto moving = std::make_shared<sensor_msgs::msg::Imu>(*samples.back());
  moving->angular_velocity.x=0.5;
  samples.back()=moving;
  EXPECT_FALSE(fastlio::stationary_window(samples, 1.0, 0.1, 0.05, &reason));
  EXPECT_NE(reason.find("angular velocity"), std::string::npos);
  moving->angular_velocity.x=0; moving->linear_acceleration.x=2;
  EXPECT_FALSE(fastlio::stationary_window(samples, 1.0, 0.1, 0.05, &reason));
  EXPECT_NE(reason.find("acceleration variation"), std::string::npos);
  moving->linear_acceleration.x=0;
  samples.erase(samples.begin()+10,samples.begin()+30);
  EXPECT_FALSE(fastlio::stationary_window(samples, 1.0, 0.1, 0.05, &reason));
  EXPECT_NE(reason.find("gap"), std::string::npos);
}

class MapPersistence : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char name[]="/tmp/fastlio-map-test-XXXXXX";
    const auto path = mkdtemp(name);
    ASSERT_NE(path, nullptr);
    directory=path; filename=directory+"/map.pcd";
    for (int i=0; i<120; ++i) archive.add(i, -0.1f, 0.1f, i);
    metadata.extrinsic_T = Eigen::Vector3d(0,0,-0.15);
  }
  void TearDown() override
  {
    std::remove(filename.c_str()); std::remove((filename+".yaml").c_str());
    rmdir(directory.c_str());
  }
  fastlio::MapArchive archive{0.2};
  fastlio::MapMetadata metadata;
  std::string directory, filename;
};

TEST_F(MapPersistence, RoundTripRetainsOldAndNewPointsAndMetadata)
{
  archive.save(filename, metadata);
  fastlio::MapArchive loaded(0.2);
  fastlio::MapMetadata recovered;
  ASSERT_TRUE(loaded.load(filename, recovered));
  EXPECT_EQ(loaded.cloud().size(), 120u);
  EXPECT_TRUE(recovered.extrinsic_T.isApprox(metadata.extrinsic_T));
  for (int i=0; i<100; ++i) loaded.add(0, -0.1f, 0.1f, 1);
  loaded.add(1000,0,0,3);
  EXPECT_EQ(loaded.cloud().size(), 121u);
  loaded.save(filename, recovered);
  fastlio::MapArchive again(0.2);
  EXPECT_TRUE(again.load(filename, recovered));
  EXPECT_EQ(again.cloud().size(), 121u);
}

void set_saved_pose(fastlio::MapMetadata &metadata)
{
  metadata.has_saved_pose = true;
  metadata.saved_position = Eigen::Vector3d(12.3, -4.5, 0.67);
  metadata.saved_rotation = (Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX())).toRotationMatrix();
  metadata.saved_pose_time = 1780000000.1234567;
}

TEST_F(MapPersistence, SavedBodyPoseRoundTripsWithSensorTimestampAndFrames)
{
  set_saved_pose(metadata);
  archive.save(filename, metadata);
  const auto data = YAML::LoadFile(filename+".yaml");
  EXPECT_EQ(data["version"].as<int>(), 1);
  const auto pose = data["saved_pose"];
  EXPECT_EQ(pose["frame_id"].as<std::string>(), "map");
  EXPECT_EQ(pose["child_frame_id"].as<std::string>(), "body");
  const auto q = pose["orientation_xyzw"].as<std::vector<double>>();
  ASSERT_EQ(q.size(), 4u);
  const Eigen::Quaterniond expected(metadata.saved_rotation);
  EXPECT_TRUE(Eigen::Vector4d(q[0],q[1],q[2],q[3]).isApprox(expected.coeffs(), 1e-12));
  fastlio::MapArchive loaded(0.2);
  fastlio::MapMetadata recovered;
  ASSERT_TRUE(loaded.load(filename, recovered));
  ASSERT_TRUE(recovered.has_saved_pose);
  EXPECT_TRUE(recovered.saved_position.isApprox(metadata.saved_position, 1e-12));
  EXPECT_TRUE(recovered.saved_rotation.isApprox(metadata.saved_rotation, 1e-12));
  EXPECT_DOUBLE_EQ(recovered.saved_pose_time, metadata.saved_pose_time);

  // Time zero is a valid historical seed in simulated sensor time; no freshness
  // comparison against a future scan is appropriate for this stored timestamp.
  metadata.saved_pose_time = 0;
  archive.save(filename, metadata);
  EXPECT_TRUE(loaded.load(filename, recovered));
  EXPECT_TRUE(recovered.has_saved_pose);
  EXPECT_DOUBLE_EQ(recovered.saved_pose_time, 0);
}

TEST_F(MapPersistence, LegacyMetadataAndBarePcdClearPreviousSavedPose)
{
  archive.save(filename, metadata);
  EXPECT_FALSE(YAML::LoadFile(filename+".yaml")["saved_pose"].IsDefined());
  fastlio::MapMetadata recovered;
  set_saved_pose(recovered);
  fastlio::MapArchive loaded(0.2);
  ASSERT_TRUE(loaded.load(filename, recovered));
  EXPECT_FALSE(recovered.has_saved_pose);
  EXPECT_TRUE(recovered.saved_rotation.isIdentity());
  EXPECT_TRUE(recovered.saved_position.isZero());
  EXPECT_DOUBLE_EQ(recovered.saved_pose_time, 0);

  set_saved_pose(recovered);
  std::remove((filename+".yaml").c_str());
  ASSERT_FALSE(loaded.load(filename, recovered));
  EXPECT_FALSE(recovered.has_saved_pose);
  EXPECT_TRUE(recovered.saved_rotation.isIdentity());
  EXPECT_TRUE(recovered.saved_position.isZero());
  EXPECT_DOUBLE_EQ(recovered.saved_pose_time, 0);
}

TEST_F(MapPersistence, InvalidStoredPoseIsRejectedWithoutReusingOldSeed)
{
  set_saved_pose(metadata);
  archive.save(filename, metadata);
  const auto original = YAML::LoadFile(filename+".yaml");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  using Mutation = std::pair<std::string, std::function<void(YAML::Node &)>>;
  const std::vector<Mutation> mutations = {
    {"null pose", [](YAML::Node &p) { p = YAML::Node(YAML::NodeType::Null); }},
    {"scalar pose", [](YAML::Node &p) { p = "bad"; }},
    {"wrong frame", [](YAML::Node &p) { p["frame_id"] = "odom"; }},
    {"wrong child frame", [](YAML::Node &p) { p["child_frame_id"] = "lidar"; }},
    {"missing frame", [](YAML::Node &p) { p.remove("frame_id"); }},
    {"missing child frame", [](YAML::Node &p) { p.remove("child_frame_id"); }},
    {"missing timestamp", [](YAML::Node &p) { p.remove("timestamp"); }},
    {"negative timestamp", [](YAML::Node &p) { p["timestamp"] = -1; }},
    {"nan timestamp", [nan](YAML::Node &p) { p["timestamp"] = nan; }},
    {"infinite timestamp", [infinity](YAML::Node &p) { p["timestamp"] = infinity; }},
    {"missing position", [](YAML::Node &p) { p.remove("position"); }},
    {"position dimensions", [](YAML::Node &p) { p["position"] = std::vector<double>{1,2}; }},
    {"nan position", [nan](YAML::Node &p) { p["position"][0] = nan; }},
    {"missing orientation", [](YAML::Node &p) { p.remove("orientation_xyzw"); }},
    {"orientation dimensions", [](YAML::Node &p) { p["orientation_xyzw"] = std::vector<double>{0,0,1}; }},
    {"zero quaternion", [](YAML::Node &p) { p["orientation_xyzw"] = std::vector<double>{0,0,0,0}; }},
    {"nonunit quaternion", [](YAML::Node &p) { p["orientation_xyzw"] = std::vector<double>{0,0,0,2}; }},
    {"infinite quaternion", [infinity](YAML::Node &p) { p["orientation_xyzw"][0] = infinity; }}
  };
  for (const auto &mutation : mutations) {
    SCOPED_TRACE(mutation.first);
    auto data = YAML::Clone(original);
    auto pose = data["saved_pose"];
    mutation.second(pose);
    { std::ofstream out(filename+".yaml"); out << data; }
    fastlio::MapArchive loaded(0.2);
    fastlio::MapMetadata recovered = metadata;
    EXPECT_THROW(loaded.load(filename, recovered), std::runtime_error);
    EXPECT_FALSE(recovered.has_saved_pose);
    EXPECT_TRUE(recovered.saved_rotation.isIdentity());
    EXPECT_TRUE(recovered.saved_position.isZero());
    EXPECT_DOUBLE_EQ(recovered.saved_pose_time, 0);
    EXPECT_TRUE(loaded.cloud().empty());
  }
}

TEST_F(MapPersistence, InvalidPoseCannotReplaceSavedMap)
{
  set_saved_pose(metadata);
  archive.save(filename, metadata);
  const auto bytes = [](const std::string &path) {
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
  };
  const auto original_pcd = bytes(filename), original_yaml = bytes(filename+".yaml");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  using Mutation = std::pair<std::string, std::function<void(fastlio::MapMetadata &)>>;
  const std::vector<Mutation> mutations = {
    {"invalid position", [nan](fastlio::MapMetadata &m) { m.saved_position.x() = nan; }},
    {"invalid timestamp", [nan](fastlio::MapMetadata &m) { m.saved_pose_time = nan; }},
    {"negative timestamp", [](fastlio::MapMetadata &m) { m.saved_pose_time = -1; }},
    {"nonfinite rotation", [nan](fastlio::MapMetadata &m) { m.saved_rotation(0,0) = nan; }},
    {"nonorthogonal rotation", [](fastlio::MapMetadata &m) { m.saved_rotation *= 2; }},
    {"reflection", [](fastlio::MapMetadata &m) { m.saved_rotation = -Eigen::Matrix3d::Identity(); }}
  };
  for (const auto &mutation : mutations) {
    SCOPED_TRACE(mutation.first);
    auto invalid = metadata;
    mutation.second(invalid);
    EXPECT_THROW(archive.save(filename, invalid), std::runtime_error);
    EXPECT_EQ(bytes(filename), original_pcd);
    EXPECT_EQ(bytes(filename+".yaml"), original_yaml);
  }
}

TEST_F(MapPersistence, LegacyFrameLoadsWithoutMovingPointsAndSavesAsMap)
{
  archive.save(filename, metadata);
  auto data = YAML::LoadFile(filename+".yaml");
  EXPECT_EQ(data["frame_id"].as<std::string>(), "map");
  data["frame_id"] = "camera_init";
  { std::ofstream out(filename+".yaml"); out << data; }
  fastlio::MapArchive loaded(0.2);
  fastlio::MapMetadata recovered;
  ASSERT_TRUE(loaded.load(filename, recovered));
  ASSERT_EQ(loaded.cloud().size(), archive.cloud().size());
  for (size_t i=0; i<archive.cloud().size(); ++i)
    EXPECT_TRUE(loaded.cloud()[i].getVector3fMap().isApprox(archive.cloud()[i].getVector3fMap()));
  EXPECT_TRUE(recovered.extrinsic_T.isApprox(metadata.extrinsic_T));
  EXPECT_TRUE(recovered.gravity.isApprox(metadata.gravity));
  loaded.save(filename, recovered);
  data = YAML::LoadFile(filename+".yaml");
  EXPECT_EQ(data["frame_id"].as<std::string>(), "map");
  data["frame_id"] = "odom";
  { std::ofstream out(filename+".yaml"); out << data; }
  EXPECT_THROW(loaded.load(filename, recovered), std::runtime_error);
}

TEST_F(MapPersistence, MismatchedMetadataFailsClosedAndLegacyPcdIsExplicit)
{
  archive.save(filename, metadata);
  std::ofstream corrupted(filename+".yaml");
  corrupted << "version: 1\nframe_id: map\nbody_frame: body\npcd_fingerprint: wrong\n";
  corrupted.close();
  fastlio::MapArchive loaded(0.2);
  EXPECT_THROW(loaded.load(filename, metadata), std::runtime_error);
  std::remove((filename+".yaml").c_str());
  EXPECT_FALSE(loaded.load(filename, metadata));
  EXPECT_EQ(loaded.cloud().size(), 120u);
}

TEST_F(MapPersistence, SaveFailuresDoNotPretendSuccess)
{
  EXPECT_THROW(archive.save(directory+"/missing/map.pcd", metadata), std::exception);
  fastlio::MapArchive empty(0.2);
  EXPECT_THROW(empty.save(filename, metadata), std::runtime_error);
  EXPECT_THROW(empty.load(directory+"/missing.pcd", metadata), std::runtime_error);
}
}
