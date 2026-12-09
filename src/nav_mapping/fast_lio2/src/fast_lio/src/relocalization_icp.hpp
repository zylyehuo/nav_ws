#pragma once

#include <cstddef>
#include <string>
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "ikd-Tree/ikd_Tree.h"

namespace fastlio
{
struct RelocalizationConfig
{
  int max_iterations = 20;
  double match_distance = 0.5;
  double min_overlap = 0.3;
  double max_rmse = 0.15;
  double max_translation = 1.0;
  double max_rotation_deg = 15.0;
  double min_eigenvalue_ratio = 1e-4;
};

struct RelocalizationResult
{
  bool success = false;
  std::string message;
  Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  double overlap = 0;
  double rmse = 0;
  size_t correspondences = 0;
  int iterations = 0;
};

// The saved body pose is a local initial guess. Refine it against the existing
// map without inserting scan points or changing the live estimator. Translation
// errors use map axes and rotation errors use body axes, as in h_share_model.
RelocalizationResult refine_relocalization_pose(
  const pcl::PointCloud<pcl::PointXYZINormal> &scan,
  KD_TREE<pcl::PointXYZINormal> &map,
  const Eigen::Matrix3d &extrinsic_rotation,
  const Eigen::Vector3d &extrinsic_translation,
  const Eigen::Matrix3d &seed_rotation,
  const Eigen::Vector3d &seed_position,
  const RelocalizationConfig &config);
}  // namespace fastlio
