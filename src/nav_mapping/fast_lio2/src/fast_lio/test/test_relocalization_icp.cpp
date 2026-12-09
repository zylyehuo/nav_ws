#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <Eigen/Geometry>
#include "relocalization_icp.hpp"

namespace
{
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;
using Tree = KD_TREE<Point>;

Point point(const Eigen::Vector3d &vector)
{
  Point value{};
  value.x = vector.x(); value.y = vector.y(); value.z = vector.z();
  return value;
}

Eigen::Matrix3d rotation(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

std::vector<std::array<float, 3>> snapshot(Tree &tree)
{
  Tree::PointVector points;
  tree.flatten(tree.Root_Node, points, NOT_RECORD);
  std::vector<std::array<float, 3>> result;
  for (const auto &p : points) result.push_back({{p.x, p.y, p.z}});
  std::sort(result.begin(), result.end());
  return result;
}

class SavedPoseRelocalization : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // Three disjoint, orthogonal surfaces constrain all six pose coordinates.
    // Neither map axes nor sensor axes coincide with the body axes.
    for (int surface = 0; surface < 3; ++surface) {
      for (int i = -10; i <= 10; ++i) {
        for (int j = -10; j <= 10; ++j) {
          Eigen::Vector3d body;
          if (surface == 0) body = Eigen::Vector3d(4.0, i * 0.15, j * 0.15);
          else if (surface == 1) body = Eigen::Vector3d(i * 0.15, 5.0, j * 0.15);
          else body = Eigen::Vector3d(i * 0.15, j * 0.15, -2.0);
          map_points.push_back(point(truth_rotation * body + truth_position));
          if (i % 2 == 0 && j % 2 == 0) {
            scan.push_back(point(extrinsic_rotation.transpose() * (body - extrinsic_translation)));
          }
        }
      }
    }
    tree.Build(map_points);
  }

  fastlio::RelocalizationResult solve(
    const Eigen::Matrix3d &seed_rotation,
    const Eigen::Vector3d &seed_position)
  {
    return fastlio::refine_relocalization_pose(
      scan, tree, extrinsic_rotation, extrinsic_translation,
      seed_rotation, seed_position, config);
  }

  Tree tree;
  Tree::PointVector map_points;
  Cloud scan;
  const Eigen::Matrix3d truth_rotation = rotation(0.15, -0.1, 0.3);
  const Eigen::Vector3d truth_position{10.0, -4.0, 2.0};
  const Eigen::Matrix3d extrinsic_rotation = rotation(-0.12, 0.08, 0.2);
  const Eigen::Vector3d extrinsic_translation{0.2, -0.1, -0.15};
  fastlio::RelocalizationConfig config;
};

TEST_F(SavedPoseRelocalization, RefinesSixDofSeedUsingLidarToBodyExtrinsicsWithoutChangingMap)
{
  const auto before = snapshot(tree);
  const int valid_before = tree.validnum();
  const auto result = solve(truth_rotation * rotation(0.015, -0.012, 0.02),
                            truth_position + Eigen::Vector3d(0.1, -0.08, 0.07));
  ASSERT_TRUE(result.success) << result.message;
  EXPECT_LT((result.position - truth_position).norm(), 1e-4);
  EXPECT_LT(Eigen::AngleAxisd(truth_rotation.transpose() * result.rotation).angle(), 1e-4);
  EXPECT_GT(result.correspondences, 300u);
  EXPECT_GT(result.overlap, 0.95);
  EXPECT_LT(result.rmse, 1e-5);
  EXPECT_GT(result.iterations, 1);
  EXPECT_EQ(tree.validnum(), valid_before);
  EXPECT_EQ(snapshot(tree), before);
}

TEST_F(SavedPoseRelocalization, AcceptsAlreadyMatchedPose)
{
  const auto result = solve(truth_rotation, truth_position);
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_LE(result.iterations, 2);
}

TEST_F(SavedPoseRelocalization, RejectsDistantPoseWithoutChangingMap)
{
  const auto before = snapshot(tree);
  const auto result = solve(truth_rotation, truth_position + Eigen::Vector3d(20, 0, 0));
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("correspondences"), std::string::npos);
  EXPECT_EQ(snapshot(tree), before);
}

TEST_F(SavedPoseRelocalization, RejectsTooFewScanPointsAndInvalidInputs)
{
  const Cloud original = scan;
  scan.resize(49);
  auto result = solve(truth_rotation, truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("insufficient"), std::string::npos);
  scan = original;
  result = solve(Eigen::Matrix3d::Zero(), truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("invalid saved pose"), std::string::npos);
  config.match_distance = std::numeric_limits<double>::quiet_NaN();
  result = solve(truth_rotation, truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("configuration"), std::string::npos);
}

TEST_F(SavedPoseRelocalization, RejectsSinglePlaneEvenWithPerfectOverlap)
{
  // A single surface cannot establish translation along the surface or yaw.
  scan.resize(121);
  const auto result = solve(truth_rotation, truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_GT(result.overlap, 0.95);
  EXPECT_NE(result.message.find("degenerate"), std::string::npos) << result.message;
}

TEST_F(SavedPoseRelocalization, RejectsLowOverlap)
{
  for (int i = 0; i < 1200; ++i) scan.push_back(point(Eigen::Vector3d(50, i * 0.01, 10)));
  const auto result = solve(truth_rotation, truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("overlap"), std::string::npos) << result.message;
}

TEST(SavedPoseRelocalizationGeometry, NearlyCoplanarSurfacesCannotConstrainHorizontalPosition)
{
  // ikd-tree owns a large fixed rebuild queue; keep it off the test stack.
  auto tree = std::make_unique<Tree>();
  Tree::PointVector map_points;
  Cloud scan;
  const std::array<Eigen::Vector2d, 4> tilts = {{
    {0.001, 0.0}, {0.0, 0.001}, {-0.001, -0.001}, {0.001, -0.001}}};
  for (int surface = 0; surface < 4; ++surface) {
    for (int i = -10; i <= 10; ++i) {
      for (int j = -10; j <= 10; ++j) {
        const double x = (surface % 2 ? 3.0 : -3.0) + i * 0.1;
        const double y = (surface / 2 ? 3.0 : -3.0) + j * 0.1;
        const auto p = point(Eigen::Vector3d(x, y,
          2.0 + tilts[surface].x() * x + tilts[surface].y() * y));
        map_points.push_back(p);
        if (i % 2 == 0 && j % 2 == 0) scan.push_back(p);
      }
    }
  }
  tree->Build(map_points);
  const auto result = fastlio::refine_relocalization_pose(
    scan, *tree, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
    Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), {});
  EXPECT_FALSE(result.success);
  EXPECT_GT(result.overlap, 0.95);
  EXPECT_NE(result.message.find("degenerate"), std::string::npos) << result.message;
}

TEST_F(SavedPoseRelocalization, EnforcesTranslationAndRotationCorrectionLimits)
{
  config.max_translation = 0.04;
  auto result = solve(truth_rotation, truth_position + Eigen::Vector3d(0.1, -0.08, 0.07));
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("translation correction"), std::string::npos) << result.message;
  config.max_translation = 1.0;
  config.max_rotation_deg = 0.1;
  result = solve(truth_rotation * rotation(0.015, -0.012, 0.02), truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("rotation correction"), std::string::npos) << result.message;
}

TEST_F(SavedPoseRelocalization, IterationLimitCannotReportPrematureSuccess)
{
  config.max_iterations = 1;
  const auto result = solve(truth_rotation * rotation(0.015, -0.012, 0.02),
                            truth_position + Eigen::Vector3d(0.1, -0.08, 0.07));
  EXPECT_FALSE(result.success);
  EXPECT_NE(result.message.find("did not converge"), std::string::npos) << result.message;
}

TEST_F(SavedPoseRelocalization, RejectsHighResidualAfterConvergence)
{
  for (size_t index = 0; index < scan.size(); ++index) {
    auto &p = scan[index];
    const Eigen::Vector3d lidar(p.x, p.y, p.z);
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    normal(static_cast<int>(index / 121)) = (index % 2 == 0) ? 0.025 : -0.025;
    p = point(lidar + extrinsic_rotation.transpose() * normal);
  }
  config.max_rmse = 0.001;
  const auto result = solve(truth_rotation, truth_position);
  EXPECT_FALSE(result.success);
  EXPECT_GT(result.rmse, 0.01);
  EXPECT_NE(result.message.find("RMSE"), std::string::npos) << result.message;
}

TEST_F(SavedPoseRelocalization, IgnoresNonFiniteReturnsAndBoundsSampleCount)
{
  const Cloud original = scan;
  for (int repeat = 0; repeat < 10; ++repeat) scan += original;
  for (size_t index = 0; index < scan.size(); index += 13) {
    scan[index].x = std::numeric_limits<float>::quiet_NaN();
  }
  const auto result = solve(truth_rotation, truth_position);
  EXPECT_TRUE(result.success) << result.message;
  EXPECT_LE(result.correspondences, 2000u);
}
}  // namespace
