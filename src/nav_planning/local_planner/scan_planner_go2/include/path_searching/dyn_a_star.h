#ifndef _DYN_A_STAR_H_
#define _DYN_A_STAR_H_

#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <scan_planner_go2/environment/grid_map.h>
#include <queue>
#include <chrono>
#include <limits>
#include <memory>

constexpr double inf = std::numeric_limits<double>::infinity();
struct GridNode;
typedef GridNode *GridNodePtr;

enum ASTAR_RET { SUCCESS, INIT_ERR, SEARCH_ERR };

struct GridNode {
  enum enum_state { OPENSET = 1, CLOSEDSET = 2, UNDEFINED = 3 };

  int rounds{0}; // Distinguish every call
  enum enum_state state { UNDEFINED };
  Eigen::Vector3i index;

  double gScore{inf}, fScore{inf};
  GridNodePtr cameFrom{NULL};
};

// Match SCAN's queue order. The optimizer uses the resulting A* path
// to construct plane intersections and rebound directions.
class NodeComparator {
public:
  bool operator()(const GridNode *a, const GridNode *b) const {
    return a->fScore > b->fScore;
  }
};

class AStar {
private:
  GridMap::Ptr grid_map_;

  inline void coord2gridIndexFast(const double x, const double y, const double z, int &id_x,
                                  int &id_y, int &id_z);

  double getDiagHeu(GridNodePtr node1, GridNodePtr node2);
  double getManhHeu(GridNodePtr node1, GridNodePtr node2);
  double getEuclHeu(GridNodePtr node1, GridNodePtr node2);
  inline double getHeu(GridNodePtr node1, GridNodePtr node2);

  bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt,
                                             const Eigen::Vector3d end_pt,
                                             Eigen::Vector3i &start_idx, Eigen::Vector3i &end_idx);

  inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i &index) const;
  inline bool Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const;

  // bool (*checkOccupancyPtr)( const Eigen::Vector3d &pos );

  inline int checkOccupancy(const Eigen::Vector3d &pos, const double yaw) {
    return grid_map_->getInflateOccupancy(pos, yaw);
  }

  std::vector<int> horizontalSearchCells(const Eigen::Vector3i &start,
                                         const Eigen::Vector3i &end) const;
  std::vector<GridNodePtr> retrievePath(GridNodePtr current);

  double step_size_, inv_step_size_;
  Eigen::Vector3d center_;
  Eigen::Vector3i CENTER_IDX_, POOL_SIZE_;
  const double tie_breaker_ = 1.0 + 1.0 / 10000;

  std::vector<GridNodePtr> gridPath_;

  // Stable node addresses, allocated only for cells reached by the search.
  std::vector<std::unique_ptr<GridNode>> grid_nodes_;
  GridNodePtr nodeAt(const Eigen::Vector3i &index);
  std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> openSet_;

  std::chrono::steady_clock::time_point deadline_{std::chrono::steady_clock::time_point::max()};
  int rounds_{0};
  std::string debug_snapshot_path_;

public:
  typedef std::shared_ptr<AStar> Ptr;

  void setDeadline(std::chrono::steady_clock::time_point deadline) { deadline_ = deadline; }
  bool deadlineReached() const { return std::chrono::steady_clock::now() >= deadline_; }

  AStar(){};
  ~AStar() = default;

  void initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size);
  void setDebugSnapshotPath(const std::string &path) { debug_snapshot_path_ = path; }

  ASTAR_RET AstarSearch(double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt,
                        std::vector<int> *exhausted_search = nullptr);

  std::vector<Eigen::Vector3d> getPath();
};

inline double AStar::getHeu(GridNodePtr node1, GridNodePtr node2) {
  return tie_breaker_ * getDiagHeu(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i &index) const {
  return ((index - CENTER_IDX_).cast<double>() * step_size_) + center_;
};

inline bool AStar::Coord2Index(const Eigen::Vector3d &pt, Eigen::Vector3i &idx) const {
  // Match upstream SCAN's local-grid conversion, including truncation
  // toward zero for negative offsets. Keep the projected Z index in sync.
  idx = ((pt - center_) * inv_step_size_ + Eigen::Vector3d::Constant(0.5))
            .cast<int>() + CENTER_IDX_;

  if (idx(0) < 0 || idx(0) >= POOL_SIZE_(0) || idx(1) < 0 || idx(1) >= POOL_SIZE_(1) ||
      idx(2) < 0 || idx(2) >= POOL_SIZE_(2)) {
    RCLCPP_ERROR(rclcpp::get_logger("path_searching"), "Ran out of pool, index=%d %d %d", idx(0),
                 idx(1), idx(2));
    return false;
  }

  return true;
};

#endif
