#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <limits>
#include <vector>

namespace nav_trajectory {
// Geometric polyline operations only. Map validity, lookahead, goal tolerance
// and replanning policy belong to the consuming planner.
class ReferenceRoute {
public:
  bool assign(const std::vector<Eigen::Vector3d> &input) {
    std::vector<Eigen::Vector3d> clean;
    for (const auto &p : input) {
      if (!p.allFinite())
        return false;
      if (clean.empty() || (p - clean.back()).norm() > 1e-4)
        clean.push_back(p);
    }
    if (clean.size() < 2)
      return false;
    points_ = std::move(clean);
    segment_ = 0;
    fraction_ = 0.;
    return true;
  }

  Eigen::Vector3d target(const Eigen::Vector3d &position, double distance,
                         Eigen::Vector3d *tangent = nullptr) {
    double best = std::numeric_limits<double>::infinity();
    std::size_t nearest = segment_;
    double fraction = fraction_;
    for (std::size_t i = segment_; i + 1 < points_.size(); ++i) {
      const Eigen::Vector3d d = points_[i + 1] - points_[i];
      const double t = std::clamp((position - points_[i]).dot(d) / d.squaredNorm(),
                                  i == segment_ ? fraction_ : 0., 1.);
      const double error = (position - points_[i] - t * d).squaredNorm();
      if (error < best) {
        best = error;
        nearest = i;
        fraction = t;
      } else if (i > nearest + 1)
        break;
    }
    segment_ = nearest;
    fraction_ = fraction;
    Eigen::Vector3d point =
        points_[segment_] + fraction_ * (points_[segment_ + 1] - points_[segment_]);
    for (std::size_t i = segment_ + 1; i < points_.size(); ++i) {
      const Eigen::Vector3d d = points_[i] - point;
      const double length = d.norm();
      if (length > distance && length > 1e-9) {
        if (tangent)
          *tangent = d / length;
        return point + d * (distance / length);
      }
      distance -= length;
      point = points_[i];
    }
    if (tangent)
      *tangent = (points_.back() - points_[points_.size() - 2]).normalized();
    return points_.back();
  }

  const Eigen::Vector3d &end() const {
    return points_.back();
  }

private:
  std::vector<Eigen::Vector3d> points_;
  std::size_t segment_ = 0;
  double fraction_ = 0.;
};
} // namespace nav_trajectory
