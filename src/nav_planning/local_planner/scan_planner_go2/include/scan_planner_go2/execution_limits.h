#pragma once

#include <nav_trajectory/uniform_bspline.h>
#include <scan_planner_go2/spline_boundary.h>
#include <unsupported/Eigen/Polynomials>
#include <algorithm>
#include <cmath>
#include <limits>

namespace scan_planner {

// Execution limits apply to commanded world XY velocity, as in the Go2
// controller. Height remains governed by native terrain/feasibility and 3D
// collision checks; it is not a commanded vertical velocity.
// Cubic-spline acceleration is affine on each knot span. Its planar norm
// is convex, so its maximum is at a span endpoint, not on a sampling grid.
inline double maximumPlanarSplineAcceleration(nav_trajectory::UniformBspline spline) {
  auto acceleration = spline.getDerivative().getDerivative();
  const auto knots = spline.getKnot();
  double begin, end;
  spline.getTimeSpan(begin, end);
  double maximum = 0.0;
  for (int i = 0; i < knots.size(); ++i) {
    if (knots(i) < begin || knots(i) > end) continue;
    const auto value = acceleration.evaluateDeBoor(knots(i));
    if (!value.allFinite()) return std::numeric_limits<double>::infinity();
    maximum = std::max(maximum, value.head<2>().norm());
  }
  return maximum;
}

// The velocity of each cubic span is quadratic. Check endpoints and every
// stationary point of its squared norm, rather than per-axis limits or a
// sampling grid that can miss a peak between samples.
inline double maximumPlanarSplineSpeed(nav_trajectory::UniformBspline spline) {
  auto velocity = spline.getDerivative();
  const auto knots = spline.getKnot();
  double begin, end;
  spline.getTimeSpan(begin, end);
  double maximum_squared = 0.0;
  for (int i = 0; i + 1 < knots.size(); ++i) {
    const double left = std::max(begin, knots(i));
    const double right = std::min(end, knots(i + 1));
    if (right <= left) continue;
    const Eigen::Vector2d c = velocity.evaluateDeBoor(left).head<2>();
    const Eigen::Vector2d last = velocity.evaluateDeBoor(right).head<2>();
    const Eigen::Vector2d middle = velocity.evaluateDeBoor((left + right) / 2.0).head<2>();
    const Eigen::Vector2d a = 2.0 * (last + c - 2.0 * middle);
    const Eigen::Vector2d b = last - c - a;
    if (!a.allFinite() || !b.allFinite() || !c.allFinite())
      return std::numeric_limits<double>::infinity();
    maximum_squared = std::max({maximum_squared, c.squaredNorm(), last.squaredNorm()});
    Eigen::Vector4d coefficients;
    coefficients << 2.0 * b.dot(c), 2.0 * (b.squaredNorm() + 2.0 * a.dot(c)),
        6.0 * a.dot(b), 4.0 * a.squaredNorm();
    int degree = 3;
    const double epsilon = 1e-12 * std::max(1.0, coefficients.cwiseAbs().maxCoeff());
    while (degree > 0 && std::abs(coefficients(degree)) <= epsilon) --degree;
    if (degree == 0) continue;
    Eigen::PolynomialSolver<double, Eigen::Dynamic> solver;
    solver.compute(coefficients.head(degree + 1));
    for (const auto &root : solver.roots()) {
      if (std::abs(root.imag()) > 1e-8 || root.real() < 0.0 || root.real() > 1.0)
        continue;
      const double u = root.real();
      maximum_squared = std::max(maximum_squared, (a * u * u + b * u + c).squaredNorm());
    }
  }
  return std::sqrt(maximum_squared);
}

// Remove residual soft-constraint violations without another soft optimization
// that could introduce them again. Preserve the measured/planned initial state;
// the local target velocity is a reference and may decrease with retiming.
// Restoring the first three points changes the initial spans, so the caller
// must validate the complete resulting geometry before publishing it.
inline bool retimeToPlanarExecutionLimits(nav_trajectory::UniformBspline &spline,
                                    double max_speed, double max_acceleration) {
  const Eigen::Vector3d position = spline.evaluateDeBoorT(0.0);
  const Eigen::Vector3d velocity = spline.getDerivative().evaluateDeBoorT(0.0);
  const Eigen::Vector3d acceleration =
      spline.getDerivative().getDerivative().evaluateDeBoorT(0.0);
  if (velocity.head<2>().norm() > max_speed * (1.0 + 1e-6) ||
      acceleration.head<2>().norm() > max_acceleration * (1.0 + 1e-6)) return false;
  for (int attempt = 0; attempt < 6; ++attempt) {
    const double speed = maximumPlanarSplineSpeed(spline);
    const double acceleration_peak = maximumPlanarSplineAcceleration(spline);
    if (!std::isfinite(speed) || !std::isfinite(acceleration_peak))
      return false;

    // Apply the execution tolerance before taking the square root. A tolerance
    // on the time scale alone allows twice that error in acceleration.
    if (speed <= max_speed * (1.0 + 1e-6) &&
        acceleration_peak <= max_acceleration * (1.0 + 1e-6))
      return true;

    const double ratio = std::max(speed / max_speed,
                                  std::sqrt(acceleration_peak / max_acceleration));
    const double interval = spline.getInterval() * ratio * (1.0 + 1e-5);
    Eigen::MatrixXd points = spline.getControlPoint();
    enforceCubicStartState(points, interval, position, velocity, acceleration);
    spline = nav_trajectory::UniformBspline(points, 3, interval);
  }
  return maximumPlanarSplineSpeed(spline) <= max_speed * (1.0 + 1e-6) &&
      maximumPlanarSplineAcceleration(spline) <= max_acceleration * (1.0 + 1e-6);
}

} // namespace scan_planner
