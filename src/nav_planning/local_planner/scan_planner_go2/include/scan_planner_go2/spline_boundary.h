#pragma once

#include <Eigen/Core>
#include <nav_trajectory/uniform_bspline.h>
#include <cmath>

namespace scan_planner {

inline double initialSplineInterval(double target_distance, double control_point_distance,
                                    double max_speed) {
  return control_point_distance / max_speed * (target_distance > 0.1 ? 1.2 : 5.0);
}

// Retain an exact prefix of a uniform cubic at a knot boundary. No resampling,
// fitting, or derivative change: the retained spans use the same four controls.
inline bool retainUniformCubicPrefix(nav_trajectory::UniformBspline &spline,
                                     double before_time) {
  const double interval = spline.getInterval();
  const int spans = static_cast<int>(std::floor(before_time / interval - 1e-8));
  const auto points = spline.getControlPoint();
  if (spans < 1 || spans + 3 >= points.cols()) return false;
  spline = nav_trajectory::UniformBspline(points.leftCols(spans + 3), 3, interval);
  return true;
}

// Cubic uniform B-spline boundary identities. These three points are fixed
// during rebound optimization, so a least-squares initial-state residual
// cannot be repaired by that optimizer.
inline void enforceCubicStartState(Eigen::MatrixXd &points, double dt,
                                  const Eigen::Vector3d &position,
                                  const Eigen::Vector3d &velocity,
                                  const Eigen::Vector3d &acceleration) {
  const Eigen::Vector3d acceleration_term = dt * dt * acceleration;
  points.col(0) = position - dt * velocity + acceleration_term / 3.0;
  points.col(1) = position - acceleration_term / 6.0;
  points.col(2) = position + dt * velocity + acceleration_term / 3.0;
}

// At rest, p/v/a alone leave the first motion direction undefined. Preserve
// those boundary values and orient the first free control toward body heading.
// Keeping this fourth point fixed prevents a near-instant yaw change while
// the twin-cylinder footprint is still at the initial position.
inline bool alignStationaryCubicHeading(Eigen::MatrixXd &points, double interval,
                                        double yaw) {
  if (points.cols() < 8) return false;
  const Eigen::Vector3d velocity = (points.col(2) - points.col(0)) / (2.0 * interval);
  const Eigen::Vector3d acceleration =
      (points.col(2) - 2.0 * points.col(1) + points.col(0)) / (interval * interval);
  if (velocity.head<2>().norm() >= 0.01 || acceleration.head<2>().norm() >= 0.01)
    return false;
  const double distance = (points.col(3) - points.col(2)).head<2>().norm();
  points.col(3).head<2>() = points.col(2).head<2>() +
      distance * Eigen::Vector2d(std::cos(yaw), std::sin(yaw));
  return true;
}

} // namespace scan_planner
