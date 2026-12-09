#include <gtest/gtest.h>
#include <omp.h>
#include <rclcpp/rclcpp.hpp>
#include "IMU_Processing.hpp"

namespace
{
MeasureGroup stationary_scan(double start, double end)
{
  MeasureGroup scan;
  scan.lidar_beg_time = start;
  scan.lidar_end_time = end;
  PointType point{};
  point.x = 5.0f;
  scan.lidar->push_back(point);
  point.curvature = static_cast<float>((end - start) * 1000.0);
  scan.lidar->push_back(point);
  for (double t = start; t < end - 0.001; t += 0.01)
  {
    auto imu = std::make_shared<sensor_msgs::msg::Imu>();
    imu->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
    imu->linear_acceleration.z = G_m_s2;
    scan.imu.push_back(imu);
  }
  return scan;
}

class ImuTimeHandling : public ::testing::Test
{
protected:
  void SetUp() override
  {
    double limits[23];
    std::fill(std::begin(limits), std::end(limits), 0.001);
    filter.init_dyn_share(get_f, df_dx, df_dw,
      [](state_ikfom &, esekfom::dyn_share_datastruct<double> &) {}, 3, limits);
    imu.set_gyr_cov(V3D::Constant(0.1));
    imu.set_acc_cov(V3D::Constant(0.1));
    // More than MAX_INI_COUNT samples completes stationary initialization.
    imu.Process(stationary_scan(100.0, 100.2), filter, output);
    ASSERT_TRUE(output->empty());
    imu.Process(stationary_scan(100.2, 100.3), filter, output);
    ASSERT_EQ(output->size(), 2u);
  }

  ImuProcess imu;
  esekfom::esekf<state_ikfom, 12, input_ikfom> filter;
  PointCloudXYZI::Ptr output{new PointCloudXYZI};
};

TEST_F(ImuTimeHandling, StationaryIntegrationRemainsFinite)
{
  for (int i = 0; i < 5; ++i)
    imu.Process(stationary_scan(100.3 + i * 0.1, 100.4 + i * 0.1), filter, output);
  const auto state = filter.get_x();
  EXPECT_TRUE(state.pos.allFinite());
  EXPECT_TRUE(state.vel.allFinite());
  // S2 uses 9.809 m/s^2, while G_m_s2 is 9.81; allow that small residual.
  EXPECT_LT(state.pos.norm(), 0.001);
  EXPECT_LT(state.vel.norm(), 0.001);
}

TEST_F(ImuTimeHandling, MissingImuClearsPreviousCloudWithoutChangingState)
{
  const auto before = filter.get_x();
  auto scan = stationary_scan(100.3, 100.4);
  scan.imu.clear();
  imu.Process(scan, filter, output);
  EXPECT_TRUE(output->empty());
  EXPECT_TRUE(filter.get_x().pos.isApprox(before.pos));
  EXPECT_TRUE(filter.get_x().vel.isApprox(before.vel));
}

TEST_F(ImuTimeHandling, BackwardAndDuplicateScansDoNotRewindFilter)
{
  const auto before = filter.get_x();
  for (const auto &scan : {stationary_scan(100.0, 100.1), stationary_scan(100.2, 100.3)})
  {
    imu.Process(scan, filter, output);
    EXPECT_TRUE(output->empty());
    EXPECT_TRUE(filter.get_x().pos.isApprox(before.pos));
    EXPECT_TRUE(filter.get_x().vel.isApprox(before.vel));
  }
  imu.Process(stationary_scan(100.3, 100.4), filter, output);
  EXPECT_EQ(output->size(), 2u);
  EXPECT_LT(filter.get_x().pos.norm(), 0.001);
}

TEST_F(ImuTimeHandling, RejectsImuOutsideScanInterval)
{
  const auto before = filter.get_x();
  auto scan = stationary_scan(100.3, 100.4);
  scan.imu = stationary_scan(100.0, 100.1).imu;
  imu.Process(scan, filter, output);
  EXPECT_TRUE(output->empty());
  EXPECT_TRUE(filter.get_x().pos.isApprox(before.pos));
  scan.imu = stationary_scan(100.4, 100.5).imu;
  imu.Process(scan, filter, output);
  EXPECT_TRUE(output->empty());
  EXPECT_TRUE(filter.get_x().pos.isApprox(before.pos));
}

TEST_F(ImuTimeHandling, ResumeAtTiltedPoseResetsTimeAndPreservesStationaryGravity)
{
  const M3D rotation = (Eigen::AngleAxisd(0.7, V3D::UnitZ()) *
                        Eigen::AngleAxisd(0.4, V3D::UnitY())).toRotationMatrix();
  const V3D position(20, -10, 3);
  // A large gap must not be integrated. Gravity must rotate into the old map.
  imu.InitializeAtPose(stationary_scan(200.0, 201.0), rotation, position,
                       rotation * V3D(0,0,-G_m_s2), filter);
  EXPECT_TRUE(filter.get_x().pos.isApprox(position));
  EXPECT_TRUE(filter.get_x().rot.toRotationMatrix().isApprox(rotation));
  EXPECT_LT(filter.get_x().vel.norm(), 1e-9);
  for (int i=0; i<10; ++i)
    imu.Process(stationary_scan(201.0 + i*0.1, 201.1 + i*0.1), filter, output);
  EXPECT_EQ(output->size(), 2u);
  EXPECT_LT((filter.get_x().pos - position).norm(), 0.002);
  EXPECT_LT(filter.get_x().vel.norm(), 0.002);
  EXPECT_TRUE(filter.get_P().allFinite());
}
}
