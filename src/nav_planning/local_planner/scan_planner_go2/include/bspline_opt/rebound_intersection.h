#pragma once

#include <Eigen/Core>
#include <cmath>
#include <vector>

namespace scan_planner {

// Intersect the A* polyline with the control point's normal plane. Preserve
// the upstream midpoint search; success belongs to this point only.
inline bool findReboundIntersection(const Eigen::Vector3d &point,
                                    const Eigen::Vector3d &normal,
                                    const std::vector<Eigen::Vector3d> &path,
                                    Eigen::Vector3d &intersection) {
  if (path.size() < 2 || !point.allFinite() || !normal.allFinite())
    return false;

  int index = static_cast<int>(path.size()) / 2;
  double value = (path[index] - point).dot(normal);
  while (index >= 0 && index < static_cast<int>(path.size())) {
    const int previous = index;
    const double previous_value = value;
    index += value >= 0.0 ? -1 : 1;
    if (index < 0 || index >= static_cast<int>(path.size()))
      return false;

    value = (path[index] - point).dot(normal);
    if (value * previous_value <= 0.0 &&
        (std::abs(value) > 0.0 || std::abs(previous_value) > 0.0)) {
      const Eigen::Vector3d edge = path[index] - path[previous];
      const double denominator = normal.dot(edge);
      if (std::abs(denominator) < 1e-8)
        return false;
      const Eigen::Vector3d candidate =
          path[index] + edge * (normal.dot(point - path[index]) / denominator);
      if (!candidate.allFinite())
        return false;
      intersection = candidate;
      return true;
    }
  }
  return false;
}

} // namespace scan_planner
