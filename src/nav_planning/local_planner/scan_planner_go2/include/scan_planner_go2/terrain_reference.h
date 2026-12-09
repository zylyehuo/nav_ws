// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace scan_planner {
// Height initialization for a ground-contact robot. Query raw occupancy, never
// inflated occupancy: a traversable support surface is not a torso obstacle.
// No floor ID, world geometry or simulator pose is used here.
template <class Occupancy>
void fitTerrainReference(std::vector<Eigen::Vector3d> &points, double resolution,
                         double body_height, double max_step, Occupancy occupied,
                         double radius = 0.25, double offset = 0.18, double inflation_up = 0.1) {
  const int n = static_cast<int>(points.size());
  if (n < 3)
    return;
  Eigen::VectorXd target(n), weight = Eigen::VectorXd::Constant(n, 0.1);
  Eigen::VectorXd lower = Eigen::VectorXd::Constant(n, -std::numeric_limits<double>::infinity());
  int observed = 0;
  for (int i = 0; i < n; ++i) {
    target(i) = points[i].z();
    const double expected = points[i].z() - body_height;
    std::vector<double> supports;
    auto supportAt = [&](Eigen::Vector3d q, double &surface_height) {
      // Find the top of a measured surface near the expected support layer.
      // A wall continuing above this band must not become a new ground level.
      const int lo = std::floor((expected - max_step) / resolution);
      const int hi = std::ceil((expected + max_step) / resolution);
      for (int iz = hi; iz >= lo; --iz) {
        q.z() = (iz + 0.5) * resolution;
        if (occupied(q) != 1)
          continue;
        const double surface = (iz + 1) * resolution;
        bool blocked = false;
        for (int k = 1; k <= std::ceil(body_height / resolution); ++k) {
          q.z() = (iz + k + 0.5) * resolution;
          if (occupied(q) == 1) {
            blocked = true;
            break;
          }
        }
        if (!blocked) {
          surface_height = surface;
          return true;
        }
        return false;
      }
      return false;
    };
    // Use the footprint neighborhood rather than nine sparse probe rays: a
    // scanning lidar need not return a point directly under each path sample.
    const int support_cells = std::ceil(radius / resolution);
    for (int dx = -support_cells; dx <= support_cells; ++dx)
      for (int dy = -support_cells; dy <= support_cells; ++dy) {
        if (std::hypot(dx * resolution, dy * resolution) >= radius)
          continue;
        Eigen::Vector3d q = points[i];
        q.x() += dx * resolution;
        q.y() += dy * resolution;
        double surface;
        if (supportAt(q, surface))
          supports.push_back(surface);
      }
    // Sparse returns or mixed vertical layers do not establish a support plane.
    if (supports.size() < 3)
      continue;
    std::sort(supports.begin(), supports.end());
    if (supports.back() - supports.front() > max_step + resolution)
      continue;
    target(i) = supports[supports.size() / 2] + body_height;
    weight(i) = 1.0;
    ++observed;
    // The forward cylinder may be above the next tread while the body center
    // is still above the previous one. Respect that clearance during height
    // smoothing as well, using the SAME footprint as the collision checker.
    const Eigen::Vector2d delta =
        (points[std::min(i + 1, n - 1)] - points[std::max(i - 1, 0)]).head<2>();
    const double yaw = std::atan2(delta.y(), delta.x());
    const Eigen::Vector2d heading(std::cos(yaw), std::sin(yaw));
    for (double sign : {-1., 1.}) {
      const Eigen::Vector2d center = points[i].head<2>() + sign * offset * heading;
      const int cells = std::ceil(radius / resolution);
      for (int dx = -cells; dx <= cells; ++dx)
        for (int dy = -cells; dy <= cells; ++dy) {
          if (std::hypot(dx * resolution, dy * resolution) >= radius)
            continue;
          Eigen::Vector3d q(center.x() + dx * resolution, center.y() + dy * resolution,
                            points[i].z());
          double surface;
          if (supportAt(q, surface))
            lower(i) = std::max(lower(i), surface + inflation_up + resolution);
        }
    }
  }
  if (observed < 3)
    return;
  // Smooth the measured stair treads into a body-height profile. Unlike a free
  // flying trajectory this profile follows support height, not the riser faces.
  Eigen::MatrixXd h = weight.asDiagonal();
  Eigen::VectorXd rhs = weight.cwiseProduct(target);
  for (int i = 1; i + 1 < n; ++i) {
    Eigen::Vector3d d(1., -2., 1.);
    h.block<3, 3>(i - 1, i - 1) += 10.0 * d * d.transpose();
  }
  // Preserve the actual start and the requested local end exactly.
  for (int i : {0, n - 1}) {
    rhs -= h.col(i) * points[i].z();
    h.col(i).setZero();
    h.row(i).setZero();
    h(i, i) = 1.;
    rhs(i) = points[i].z();
  }
  Eigen::VectorXd height = h.ldlt().solve(rhs);
  if (!height.allFinite())
    return;
  // Solve the same convex smoothing problem with measured torso-clearance
  // lower bounds. Projected Gauss-Seidel avoids smoothing back into a riser.
  for (int iteration = 0; iteration < 1000; ++iteration) {
    double change = 0.;
    for (int i = 1; i + 1 < n; ++i) {
      const double next = std::max(lower(i), height(i) + (rhs(i) - h.row(i).dot(height)) / h(i, i));
      change = std::max(change, std::abs(next - height(i)));
      height(i) = next;
    }
    if (change < 1e-6)
      break;
  }
  for (int i = 1; i + 1 < n; ++i)
    points[i].z() = height(i);
}
}
