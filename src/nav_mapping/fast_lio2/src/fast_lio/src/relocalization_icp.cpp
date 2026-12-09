#include "relocalization_icp.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include "plane_matching.hpp"

namespace fastlio
{
namespace
{
constexpr size_t minimum_correspondences = 50;
constexpr size_t maximum_samples = 2000;
constexpr double radians_per_degree = 3.14159265358979323846 / 180.0;
// Submillimeter neighbor-switching jitter is below the precision supported by
// the voxel map. Keep rotation tighter to limit displacement of distant points.
constexpr double translation_convergence_m = 1e-3;
constexpr double rotation_convergence_rad = 1e-4;
using Matrix6 = Eigen::Matrix<double, 6, 6>;
using Vector6 = Eigen::Matrix<double, 6, 1>;

struct Evaluation
{
  Matrix6 hessian = Matrix6::Zero();
  Vector6 gradient = Vector6::Zero();
  size_t tested = 0;
  size_t matched = 0;
  double squared_error = 0;
};

bool rotation_valid(const Eigen::Matrix3d &rotation)
{
  return rotation.allFinite() &&
         (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-5 &&
         std::abs(rotation.determinant() - 1.0) < 1e-5;
}

bool config_valid(const RelocalizationConfig &config)
{
  return config.max_iterations > 0 && config.max_iterations <= 100 &&
         std::isfinite(config.match_distance) && config.match_distance > 0 &&
         std::isfinite(config.min_overlap) && config.min_overlap > 0 && config.min_overlap <= 1 &&
         std::isfinite(config.max_rmse) && config.max_rmse > 0 &&
         std::isfinite(config.max_translation) && config.max_translation > 0 &&
         std::isfinite(config.max_rotation_deg) && config.max_rotation_deg > 0 &&
         config.max_rotation_deg <= 180 &&
         std::isfinite(config.min_eigenvalue_ratio) && config.min_eigenvalue_ratio > 0 &&
         config.min_eigenvalue_ratio < 1;
}

Evaluation evaluate(
  const pcl::PointCloud<pcl::PointXYZINormal> &scan,
  KD_TREE<pcl::PointXYZINormal> &map,
  const Eigen::Matrix3d &extrinsic_rotation,
  const Eigen::Vector3d &extrinsic_translation,
  const Eigen::Matrix3d &rotation,
  const Eigen::Vector3d &position,
  double match_distance)
{
  Evaluation result;
  const size_t count = std::min(maximum_samples, scan.size());
  for (size_t sample = 0; sample < count; ++sample) {
    const auto &source = scan.points[sample * scan.size() / count];
    const Eigen::Vector3d lidar(source.x, source.y, source.z);
    if (!lidar.allFinite() || lidar.squaredNorm() < 1e-8) continue;
    ++result.tested;
    const Eigen::Vector3d body = extrinsic_rotation * lidar + extrinsic_translation;
    const Eigen::Vector3d world = rotation * body + position;
    pcl::PointXYZINormal query{};
    query.x = world.x(); query.y = world.y(); query.z = world.z();
    KD_TREE<pcl::PointXYZINormal>::PointVector neighbors;
    std::vector<float> distances;
    map.Nearest_Search(query, NUM_MATCH_POINTS, neighbors, distances, match_distance);
    if (neighbors.size() != NUM_MATCH_POINTS) continue;
    Eigen::Vector4f plane;
    if (!esti_plane(plane, neighbors, 0.1f) || !plane.allFinite()) continue;
    const Eigen::Vector3d normal = plane.head<3>().cast<double>();
    const double residual = normal.dot(world) + plane.w();
    // Use the same range-dependent residual acceptance as h_share_model.
    const double score = 1.0 - 0.9 * std::abs(residual) / std::sqrt(lidar.norm());
    if (!std::isfinite(residual) || score <= 0.9) continue;
    Vector6 jacobian;
    jacobian.head<3>() = normal;
    jacobian.tail<3>() = body.cross(rotation.transpose() * normal);
    result.hessian.noalias() += jacobian * jacobian.transpose();
    result.gradient.noalias() += jacobian * residual;
    result.squared_error += residual * residual;
    ++result.matched;
  }
  return result;
}

std::string check_evaluation(
  const Evaluation &evaluation, const RelocalizationConfig &config,
  RelocalizationResult &result, Matrix6 &scale, Matrix6 &scaled_hessian)
{
  result.correspondences = evaluation.matched;
  result.overlap = evaluation.tested == 0 ? 0.0 :
    static_cast<double>(evaluation.matched) / evaluation.tested;
  result.rmse = evaluation.matched == 0 ? 0.0 :
    std::sqrt(evaluation.squared_error / evaluation.matched);
  if (evaluation.matched < minimum_correspondences) {
    return "insufficient point-to-plane correspondences: " +
           std::to_string(evaluation.matched) + " (minimum 50)";
  }
  if (result.overlap < config.min_overlap) {
    return "point-to-plane overlap below threshold: " + std::to_string(result.overlap);
  }
  if (!evaluation.hessian.allFinite() || !evaluation.gradient.allFinite() ||
      !std::isfinite(result.rmse)) {
    return "non-finite point-to-plane system";
  }
  // Normalize the rotation block by one common lever-arm scale. Independent
  // per-axis normalization would amplify weak normal directions and could
  // disguise the degeneracy of almost coplanar surfaces.
  const double translation_energy = evaluation.hessian.topLeftCorner<3, 3>().trace();
  const double rotation_energy = evaluation.hessian.bottomRightCorner<3, 3>().trace();
  if (evaluation.hessian.diagonal().minCoeff() <= 1e-12 ||
      translation_energy <= 1e-12 || rotation_energy <= 1e-12) {
    return "degenerate point-to-plane geometry: an unconstrained pose axis";
  }
  scale = Matrix6::Identity();
  scale.bottomRightCorner<3, 3>() *= std::sqrt(translation_energy / rotation_energy);
  scaled_hessian = scale * evaluation.hessian * scale;
  const Eigen::SelfAdjointEigenSolver<Matrix6> solver(scaled_hessian);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite() ||
      solver.eigenvalues().minCoeff() <=
      config.min_eigenvalue_ratio * solver.eigenvalues().maxCoeff()) {
    return "degenerate point-to-plane geometry: insufficient independent surfaces";
  }
  return {};
}

std::string check_correction(
  const Eigen::Matrix3d &rotation, const Eigen::Vector3d &position,
  const Eigen::Matrix3d &seed_rotation, const Eigen::Vector3d &seed_position,
  const RelocalizationConfig &config)
{
  if (!rotation_valid(rotation) || !position.allFinite()) return "non-finite pose correction";
  if ((position - seed_position).norm() > config.max_translation) {
    return "translation correction exceeds the saved-pose search limit";
  }
  if (Eigen::AngleAxisd(seed_rotation.transpose() * rotation).angle() >
      config.max_rotation_deg * radians_per_degree) {
    return "rotation correction exceeds the saved-pose search limit";
  }
  return {};
}
}  // namespace

RelocalizationResult refine_relocalization_pose(
  const pcl::PointCloud<pcl::PointXYZINormal> &scan,
  KD_TREE<pcl::PointXYZINormal> &map,
  const Eigen::Matrix3d &extrinsic_rotation,
  const Eigen::Vector3d &extrinsic_translation,
  const Eigen::Matrix3d &seed_rotation,
  const Eigen::Vector3d &seed_position,
  const RelocalizationConfig &config)
{
  RelocalizationResult result;
  result.rotation = seed_rotation;
  result.position = seed_position;
  if (!config_valid(config)) {
    result.message = "invalid point-to-plane relocalization configuration";
    return result;
  }
  if (!rotation_valid(seed_rotation) || !seed_position.allFinite() ||
      !rotation_valid(extrinsic_rotation) || !extrinsic_translation.allFinite()) {
    result.message = "invalid saved pose or lidar-to-body extrinsics";
    return result;
  }
  if (scan.size() < minimum_correspondences || map.validnum() < NUM_MATCH_POINTS) {
    result.message = "insufficient scan or map points for point-to-plane relocalization";
    return result;
  }
  bool converged = false;
  double last_translation_step = 0.0;
  double last_rotation_step = 0.0;
  for (int iteration = 0; iteration < config.max_iterations; ++iteration) {
    const auto evaluation = evaluate(scan, map, extrinsic_rotation, extrinsic_translation,
                                     result.rotation, result.position, config.match_distance);
    Matrix6 scale, scaled_hessian;
    result.iterations = iteration + 1;
    result.message = check_evaluation(evaluation, config, result, scale, scaled_hessian);
    if (!result.message.empty()) return result;
    const Eigen::LDLT<Matrix6> solver(scaled_hessian);
    const Vector6 correction = -scale * solver.solve(scale * evaluation.gradient);
    if (solver.info() != Eigen::Success || !correction.allFinite()) {
      result.message = "point-to-plane pose solve failed";
      return result;
    }
    // Small capped steps keep the local linearization valid near the saved pose.
    const double step_scale = std::min(1.0, std::min(
      0.25 / std::max(correction.head<3>().norm(), 1e-12),
      5.0 * radians_per_degree / std::max(correction.tail<3>().norm(), 1e-12)));
    const Vector6 step = step_scale * correction;
    last_translation_step = step.head<3>().norm();
    last_rotation_step = step.tail<3>().norm();
    result.position += step.head<3>();
    const double angle = step.tail<3>().norm();
    if (angle > 1e-12) {
      result.rotation = result.rotation * Eigen::AngleAxisd(angle, step.tail<3>() / angle).toRotationMatrix();
    }
    result.message = check_correction(result.rotation, result.position, seed_rotation, seed_position, config);
    if (!result.message.empty()) return result;
    if (last_translation_step < translation_convergence_m && angle < rotation_convergence_rad) {
      converged = true;
      break;
    }
  }
  // Recompute associations and quality at the returned pose; stale pre-update
  // correspondences cannot authorize entering mapping mode.
  const auto evaluation = evaluate(scan, map, extrinsic_rotation, extrinsic_translation,
                                   result.rotation, result.position, config.match_distance);
  Matrix6 scale, scaled_hessian;
  result.message = check_evaluation(evaluation, config, result, scale, scaled_hessian);
  if (!result.message.empty()) return result;
  if (!converged) {
    std::ostringstream message;
    message << "point-to-plane relocalization did not converge within the iteration limit; "
            << "last_translation_step=" << last_translation_step << " m, last_rotation_step="
            << last_rotation_step << " rad";
    result.message = message.str();
    return result;
  }
  if (result.rmse > config.max_rmse) {
    result.message = "point-to-plane RMSE exceeds threshold: " + std::to_string(result.rmse);
    return result;
  }
  result.success = true;
  std::ostringstream message;
  message << "point-to-plane relocalization matched; correspondences=" << result.correspondences
          << ", overlap=" << result.overlap << ", rmse=" << result.rmse;
  result.message = message.str();
  return result;
}
}  // namespace fastlio
