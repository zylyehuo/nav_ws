// Go2 terrain input for EGO-2D. Copyright (c) 2026 Yiliang Zhou.
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <plan_manage/planner_interface.h>
#include <vector>

// Project only the surface connected to the vehicle into the vehicle's XY grid.
// All inputs are live world-frame returns. No route, world mesh or ground truth.
namespace ego_go2 {
class GroundProjection {
  using Point = ego_planner::ObstacleInfo;
  // The vehicle adapter crops returns at 10 m. Keep an extra cell for rounding.
  static constexpr int half = 51, width = 2 * half + 1;
  static constexpr double cell = .20, step = .18;
  struct Column {
    float low = std::numeric_limits<float>::infinity();
    float high = -std::numeric_limits<float>::infinity();
    bool support = false;
  };
  std::vector<Column> cells;
  double x, y, ground;
  int index(const Point &p) const {
    long u = std::lround((p.x - x) / cell), v = std::lround((p.y - y) / cell);
    if (std::abs(u) > half || std::abs(v) > half)
      return -1;
    return (v + half) * width + u + half;
  }

public:
  GroundProjection(double bx, double by, double z)
      : cells(width * width), x(bx), y(by), ground(z) {}
  void add(const Point &p) {
    if (p.z < ground - 1.0 || p.z > ground + 1.0)
      return;
    const int i = index(p);
    if (i < 0)
      return;
    auto &c = cells[i];
    c.low = std::min(c.low, p.z);
    c.high = std::max(c.high, p.z);
  }
  void connect() {
    std::vector<int> queue;
    for (int i = 0; i < width * width; ++i) {
      auto &c = cells[i];
      if (std::hypot(i % width - half, i / width - half) * cell <= .75 &&
          std::abs(c.low - ground) < step) {
        c.support = true;
        queue.push_back(i);
      }
    }
    // Allow one missing return between adjacent scan lines.
    for (size_t k = 0; k < queue.size(); ++k) {
      const int i = queue[k];
      for (int dx = -2; dx <= 2; ++dx)
        for (int dy = -2; dy <= 2; ++dy) {
          int j = i + dx + dy * width;
          if (j < 0 || j >= width * width || j % width - i % width != dx || dx * dx + dy * dy > 4)
            continue;
          if (!cells[j].support && std::abs(cells[j].low - cells[i].low) <= step) {
            cells[j].support = true;
            queue.push_back(j);
          }
        }
    }
  }
  bool obstacle(const Point &p, double clearance, double ceiling) const {
    const int i = index(p);
    if (i < 0)
      return false;
    const auto &c = cells[i];
    if (c.support)
      return p.z - c.low > std::max(clearance, step) && p.z - c.low < ceiling;
    // Isolated higher storeys are not ground-level obstacles.
    return c.high - c.low > step && p.z - ground > clearance && p.z - ground < ceiling;
  }
  void edges(std::vector<Point> &out) const {
    // Adjacent dense ground cells ending in a strip with no returns delimit
    // the near-field support. Ignore single missing cells and the lidar blind spot.
    for (int i = 0; i < width * width; ++i) {
      const auto &c = cells[i];
      if (!c.support)
        continue;
      int u = i % width - half, v = i / width - half;
      double r = std::hypot(u, v) * cell;
      if (r < .6 || r > 2.0)
        continue;
      for (int dir : {-1, 1, -width, width}) {
        int along = std::abs(dir) == 1 ? width : 1;
        if ((along == width ? u : v) * dir <= 0)
          continue;
        int floor_count = 0, other = 0;
        for (int a = -1; a <= 1; ++a) {
          int j = i + along * a;
          for (int b = -1; b <= 0; ++b)
            floor_count += cells[j + b * dir].support;
          for (int b = 1; b <= 3; ++b)
            other += cells[j + b * dir].support;
        }
        if (floor_count >= 5 && other == 0) {
          out.push_back({float(x + u * cell), float(y + v * cell), float(c.low)});
          break;
        }
      }
    }
  }
};
} // namespace ego_go2
