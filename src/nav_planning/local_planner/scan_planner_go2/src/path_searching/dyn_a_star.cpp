#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>

using namespace std;
using namespace Eigen;

GridNodePtr AStar::nodeAt(const Eigen::Vector3i &index) {
  const size_t address =
      (static_cast<size_t>(index.x()) * POOL_SIZE_.y() + index.y()) * POOL_SIZE_.z() + index.z();
  auto &node = grid_nodes_[address];
  if (!node)
    node = std::make_unique<GridNode>();
  return node.get();
}

void AStar::initGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size) {
  POOL_SIZE_ = pool_size;
  CENTER_IDX_ = pool_size / 2;

  openSet_ = decltype(openSet_){};
  gridPath_.clear();
  grid_nodes_.clear();
  grid_nodes_.resize(static_cast<size_t>(POOL_SIZE_.x()) * POOL_SIZE_.y() * POOL_SIZE_.z());
  rounds_ = 0;

  grid_map_ = occ_map;
}

double AStar::getDiagHeu(GridNodePtr node1, GridNodePtr node2) {
  double dx = abs(node1->index(0) - node2->index(0));
  double dy = abs(node1->index(1) - node2->index(1));
  double dz = abs(node1->index(2) - node2->index(2));

  double h = 0.0;
  int diag = min(min(dx, dy), dz);
  dx -= diag;
  dy -= diag;
  dz -= diag;

  if (dx == 0) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
  }
  if (dy == 0) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
  }
  if (dz == 0) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
  }
  return h;
}

double AStar::getManhHeu(GridNodePtr node1, GridNodePtr node2) {
  double dx = abs(node1->index(0) - node2->index(0));
  double dy = abs(node1->index(1) - node2->index(1));
  double dz = abs(node1->index(2) - node2->index(2));

  return dx + dy + dz;
}

double AStar::getEuclHeu(GridNodePtr node1, GridNodePtr node2) {
  return (node2->index - node1->index).norm();
}

vector<GridNodePtr> AStar::retrievePath(GridNodePtr current) {
  vector<GridNodePtr> path;
  path.push_back(current);

  while (current->cameFrom != NULL) {
    current = current->cameFrom;
    path.push_back(current);
  }

  return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Vector3d start_pt, Vector3d end_pt,
                                                  Vector3i &start_idx, Vector3i &end_idx) {
  if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
    return false;

  Eigen::Vector3d start_to_end = end_pt - start_pt;
  if (start_to_end.norm() < 1e-6)
    return false;
  const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
  start_to_end.normalize();

  int occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
  if (occ) {
    //ROS_WARN("Start point is insdide an obstacle.");
    do {
      start_pt -= start_to_end * step_size_;
      if (!Coord2Index(start_pt, start_idx))
        return false;

      occ = checkOccupancy(Index2Coord(start_idx), path_yaw);
      if (occ == -1) {
        RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "[Astar] Start point outside the map region.");
        return false;
      }
    } while (occ);
  }

  occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
  if (occ) {
    //ROS_WARN("End point is insdide an obstacle.");
    do {
      end_pt += start_to_end * step_size_;
      if (!Coord2Index(end_pt, end_idx))
        return false;

      occ = checkOccupancy(Index2Coord(end_idx), path_yaw);
      if (occ == -1) {
        RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "[Astar] End point outside the map region.");
        return false;
      }
    } while (occ);
  }

  return true;
}

ASTAR_RET AStar::AstarSearch(const double step_size, Vector3d start_pt, Vector3d end_pt) {
  const auto time_1 = std::chrono::steady_clock::now();
  ++rounds_;

  step_size_ = step_size;
  inv_step_size_ = 1 / step_size;
  center_ = (start_pt + end_pt) / 2;

  Vector3i start_idx, end_idx;
  if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx)) {
    RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
                 "Unable to handle the initial or end point, force return!");
    return ASTAR_RET::INIT_ERR;
  }

  const Eigen::Vector3d search_start = Index2Coord(start_idx);
  const Eigen::Vector3d search_end = Index2Coord(end_idx);
  const Eigen::Vector2d search_start_xy = search_start.head<2>();
  const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
  const double search_xy_len2 = search_xy_delta.squaredNorm();

  auto interpolateZIndexOnSearchPlane = [&](const int x_idx, const int y_idx) -> int {
    if (search_xy_len2 < 1e-8)
      return start_idx(2);

    Eigen::Vector3i sample_idx(x_idx, y_idx, start_idx(2));
    const Eigen::Vector2d sample_xy = Index2Coord(sample_idx).head<2>();
    double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
    ratio = std::max(0.0, std::min(1.0, ratio));

    const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
    return static_cast<int>((z - center_(2)) * inv_step_size_ + 0.5) + CENTER_IDX_(2);
  };

  // if ( start_pt(0) > -1 && start_pt(0) < 0 )
  //     cout << "start_pt=" << start_pt.transpose() << " end_pt=" << end_pt.transpose() << endl;

  GridNodePtr startPtr = nodeAt(start_idx);
  GridNodePtr endPtr = nodeAt(end_idx);

  std::priority_queue<OpenSetEntry, std::vector<OpenSetEntry>, NodeComparator> empty;
  openSet_.swap(empty);

  GridNodePtr neighborPtr = NULL;
  GridNodePtr current = NULL;

  endPtr->index = end_idx;

  startPtr->index = start_idx;
  startPtr->rounds = rounds_;
  startPtr->gScore = 0;
  startPtr->fScore = getHeu(startPtr, endPtr);
  startPtr->state = GridNode::OPENSET; //put start node in open set
  startPtr->cameFrom = NULL;
  openSet_.push({startPtr, startPtr->gScore, startPtr->fScore}); //put start in open set

  double tentative_gScore;

  int num_iter = 0;
  while (!openSet_.empty()) {
    const auto time_2 = std::chrono::steady_clock::now();
    if (time_2 >= deadline_)
      return ASTAR_RET::SEARCH_ERR;
    if (std::chrono::duration<double>(time_2 - time_1).count() > 0.2) {
      RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                  "Failed in A-star path search: 0.2 second time limit exceeded");
      return ASTAR_RET::SEARCH_ERR;
    }
    num_iter++;
    const auto entry = openSet_.top();
    openSet_.pop();
    current = entry.node;
    if (current->state == GridNode::CLOSEDSET || entry.g_score != current->gScore)
      continue;

    // if ( num_iter < 10000 )
    //     cout << "current=" << current->index.transpose() << endl;

    if (current->index(0) == endPtr->index(0) && current->index(1) == endPtr->index(1) &&
        current->index(2) == endPtr->index(2)) {
      // ros::Time time_2 = ros::Time::now();
      // printf("\033[34mA star iter:%d, time:%.3f\033[0m\n",num_iter, (time_2 - time_1).toSec()*1000);
      // if((time_2 - time_1).toSec() > 0.1)
      //     ROS_WARN("Time consume in A star path finding is %f", (time_2 - time_1).toSec() );
      gridPath_ = retrievePath(current);
      // One-shot, opt-in diagnostic: freeze the exact directed search graph
      // while the map is unchanged. This is not a published map snapshot from
      // a different callback/time, and does not change search decisions.
      const double chord = (search_end - search_start).norm();
      const double length = current->gScore * step_size_;
      if (!debug_snapshot_path_.empty() && length > 1.0 && length > 2.0 * chord) {
        std::ofstream dump(debug_snapshot_path_);
        debug_snapshot_path_.clear();
        if (dump) {
          const auto vector_json = [&dump](const auto &v) {
            dump << '[' << v(0) << ',' << v(1) << ',' << v(2) << ']';
          };
          dump << std::setprecision(17) << "{\"step\":" << step_size_ << ",\"center\":";
          vector_json(center_);
          dump << ",\"center_index\":"; vector_json(CENTER_IDX_);
          dump << ",\"start\":"; vector_json(start_idx);
          dump << ",\"goal\":"; vector_json(end_idx);
          dump << ",\"requested_start\":"; vector_json(start_pt);
          dump << ",\"requested_goal\":"; vector_json(end_pt);
          dump << ",\"astar_length\":" << length << ",\"nodes\":[";
          bool first = true;
          for (int x = 1; x < POOL_SIZE_(0) - 1; ++x)
            for (int y = 1; y < POOL_SIZE_(1) - 1; ++y) {
              const int z = interpolateZIndexOnSearchPlane(x, y);
              unsigned mask = 0;
              unsigned bit = 0;
              for (int dx = -1; dx <= 1; ++dx)
                for (int dy = -1; dy <= 1; ++dy) {
                  if (dx == 0 && dy == 0) continue;
                  if (z < 1 || z >= POOL_SIZE_(2) - 1 ||
                      checkOccupancy(Index2Coord(Eigen::Vector3i(x, y, z)),
                                     std::atan2(double(dy), double(dx))))
                    mask |= 1u << bit;
                  ++bit;
                }
              if (!first) dump << ',';
              first = false;
              dump << '[' << x << ',' << y << ',' << z << ',' << mask << ']';
            }
          dump << "],\"path\":[";
          first = true;
          for (auto it = gridPath_.rbegin(); it != gridPath_.rend(); ++it) {
            if (!first) dump << ',';
            first = false;
            vector_json((*it)->index);
          }
          dump << "]}\n";
        }
      }
      return ASTAR_RET::SUCCESS;
    }
    current->state = GridNode::CLOSEDSET; //move current node from open set to closed set.

    for (int dx = -1; dx <= 1; dx++)
      for (int dy = -1; dy <= 1; dy++) {
        if (dx == 0 && dy == 0)
          continue;

        Vector3i neighborIdx;
        neighborIdx(0) = (current->index)(0) + dx;
        neighborIdx(1) = (current->index)(1) + dy;
        neighborIdx(2) = interpolateZIndexOnSearchPlane(neighborIdx(0), neighborIdx(1));

        if (neighborIdx(0) < 1 || neighborIdx(0) >= POOL_SIZE_(0) - 1 || neighborIdx(1) < 1 ||
            neighborIdx(1) >= POOL_SIZE_(1) - 1 || neighborIdx(2) < 1 ||
            neighborIdx(2) >= POOL_SIZE_(2) - 1) {
          continue;
        }

        neighborPtr = nodeAt(neighborIdx);
        neighborPtr->index = neighborIdx;

        bool flag_explored = neighborPtr->rounds == rounds_;

        if (flag_explored && neighborPtr->state == GridNode::CLOSEDSET) {
          continue; //in closed set.
        }

        const double neighbor_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
        if (checkOccupancy(Index2Coord(neighborPtr->index), neighbor_yaw)) {
          continue;
        }
        // A blocked approach has not discovered this node. With a yaw-aware
        // footprint another incoming direction may be free; do not expose
        // state/gScore left over from a previous search as this round's data.
        neighborPtr->rounds = rounds_;

        const int dz = neighborIdx(2) - current->index(2);
        double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
        tentative_gScore = current->gScore + static_cost;

        if (!flag_explored) {
          //discover a new node
          neighborPtr->state = GridNode::OPENSET;
          neighborPtr->cameFrom = current;
          neighborPtr->gScore = tentative_gScore;
          neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
          openSet_.push({neighborPtr, neighborPtr->gScore, neighborPtr->fScore}); //put neighbor in open set and record it.
        } else if (tentative_gScore < neighborPtr->gScore) { //in open set and need update
          neighborPtr->cameFrom = current;
          neighborPtr->gScore = tentative_gScore;
          neighborPtr->fScore = tentative_gScore + getHeu(neighborPtr, endPtr);
          openSet_.push({neighborPtr, neighborPtr->gScore, neighborPtr->fScore});
        }
      }
  }

  const auto time_2 = std::chrono::steady_clock::now();

  const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
  if (elapsed > 0.1)
    RCLCPP_WARN(rclcpp::get_logger("path_searching"), "A-star path search took %.3fs, iter=%d",
                elapsed, num_iter);

  return ASTAR_RET::SEARCH_ERR;
}

vector<Vector3d> AStar::getPath() {
  vector<Vector3d> path;

  for (auto ptr : gridPath_)
    path.push_back(Index2Coord(ptr->index));

  reverse(path.begin(), path.end());
  return path;
}
