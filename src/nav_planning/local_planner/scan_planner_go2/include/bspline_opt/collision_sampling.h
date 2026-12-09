#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace scan_planner {

inline double collisionTangentYaw(const Eigen::Vector3d &tangent, double stationary_yaw) {
  // Below 1 cm/s, millimetre-per-second odometry noise cannot determine body
  // heading. Use the same velocity-direction cutoff as the controller.
  return tangent.head<2>().squaredNorm() < 1e-4
             ? stationary_yaw : std::atan2(tangent.y(), tangent.x());
}

// Bound spacing on each segment, rather than using the whole path's chord.
inline int collisionSegmentSamples(const Eigen::Vector3d &from, const Eigen::Vector3d &to,
                                   double resolution) {
  return std::max(1, static_cast<int>(std::ceil((to - from).norm() / (0.5 * resolution))));
}

// A B-spline derivative lies in the convex hull of its derivative control
// points. Their maximum norm therefore bounds translational speed, including
// on a curved path whose endpoint chord can be arbitrarily short.
inline double collisionTimeStep(const Eigen::MatrixXd &velocity_control_points,
                                double duration, double resolution) {
  const double speed_bound = velocity_control_points.colwise().norm().maxCoeff();
  // Match the 10 ms runtime collision monitor even at low translation speed.
  // A coarse spatial step can skip a short intersection at a voxel corner;
  // the offset cylinders can also move faster than the body during turning.
  constexpr double monitor_step = 0.01;
  return speed_bound > 1e-9
             ? std::min({duration, monitor_step, 0.5 * resolution / speed_bound})
             : std::min(duration, monitor_step);
}

} // namespace scan_planner
