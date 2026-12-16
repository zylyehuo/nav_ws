#include "bspline_opt/bspline_optimizer.h"
#include "bspline_opt/collision_sampling.h"
#include <scan_planner_go2/spline_boundary.h>
#include "bspline_opt/rebound_intersection.h"
#include "bspline_opt/gradient_descent_optimizer.h"
#include <algorithm>
#include <chrono>
#include <cmath>
// using namespace std;

namespace scan_planner {

void BsplineOptimizer::setParam(rclcpp::Node *node) {
  const auto get_double = [node](const std::string &name, double default_value) {
    if (!node->has_parameter(name))
      node->declare_parameter<double>(name, default_value);
    return node->get_parameter(name).as_double();
  };
  lambda1_ = get_double("optimization.lambda_smooth", -1.0);
  lambda2_ = get_double("optimization.lambda_collision", -1.0);
  lambda3_ = get_double("optimization.lambda_feasibility", -1.0);
  lambda4_ = get_double("optimization.lambda_fitness", -1.0);
  dist0_ = get_double("optimization.dist0", -1.0);
  max_vel_ = get_double("optimization.max_vel", -1.0);
  max_acc_ = get_double("optimization.max_acc", -1.0);
  if (!node->has_parameter("optimization.order"))
    node->declare_parameter<int>("optimization.order", 3);
  order_ = static_cast<int>(node->get_parameter("optimization.order").as_int());
}

void BsplineOptimizer::setEnvironment(const GridMap::Ptr &env) {
  this->grid_map_ = env;
}

double BsplineOptimizer::estimateSegmentYaw(const Eigen::Vector3d &from,
                                            const Eigen::Vector3d &to) const {
  Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
  // A stationary segment has no tangent. Use the measured initial heading,
  // matching the FSM's collision check, rather than inventing world-axis yaw.
  if (diff.squaredNorm() < 1e-8)
    return initial_yaw_;
  return std::atan2(diff(1), diff(0));
}

double BsplineOptimizer::estimateControlPointYaw(const Eigen::MatrixXd &q, int id) const {
  if (q.cols() <= 1)
    return initial_yaw_;

  int prev_id = std::max(0, id - 1);
  int next_id = std::min(static_cast<int>(q.cols()) - 1, id + 1);
  return estimateSegmentYaw(q.col(prev_id), q.col(next_id));
}

void BsplineOptimizer::setControlPoints(const Eigen::MatrixXd &points) {
  cps_.points = points;
}

void BsplineOptimizer::setBsplineInterval(const double &ts) {
  bspline_interval_ = ts;
}

/* This function is very similar to check_collision_and_rebound(). 
   * It was written separately, just because I did it once and it has been running stably since March 2020.
   * But I will merge then someday.*/
bool BsplineOptimizer::initControlPoints(
    Eigen::MatrixXd &init_points, bool flag_first_init,
    std::vector<std::vector<Eigen::Vector3d>> &a_star_paths) {
  a_star_paths.clear();

  if (flag_first_init) {
    cps_.clearance = dist0_;
    cps_.resize(init_points.cols());
    cps_.points = init_points;
  }

  /*** Segment the initial trajectory according to obstacles ***/
  constexpr int ENOUGH_INTERVAL = 2;
  int in_id = -1, out_id = -1;
  vector<std::pair<int, int>> segment_ids;
  int same_occ_state_times = ENOUGH_INTERVAL + 1;
  bool occ, last_occ = false;
  bool flag_got_start = false, flag_got_end = false, flag_got_end_maybe = false;
  int i_end = (int)init_points.cols() - order_ -
              ((int)init_points.cols() - 2 * order_) / 3; // only check closed 2/3 points.
  // Limit discovery to the native near 2/3 window, but finish any collision
  // that starts inside it. Truncating an open segment drops its A* guidance
  // even though the same collision is checked on the resulting spline.
  const int last_segment = static_cast<int>(init_points.cols()) - order_;
  for (int i = order_; i <= last_segment && (i <= i_end || flag_got_start); ++i) {
    const int samples = collisionSegmentSamples(init_points.col(i - 1), init_points.col(i),
                                                grid_map_->getResolution());
    for (int sample = 0; sample <= samples; ++sample) {
      const double a = 1.0 - static_cast<double>(sample) / samples;
      Eigen::Vector3d sample_pt = a * init_points.col(i - 1) + (1 - a) * init_points.col(i);
      double sample_yaw = estimateSegmentYaw(init_points.col(i - 1), init_points.col(i));
      occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);
      // cout << setprecision(5);
      // cout << (a * init_points.col(i-1) + (1-a) * init_points.col(i)).transpose() << " occ1=" << occ << endl;

      if (occ && !last_occ) {
        if (same_occ_state_times > ENOUGH_INTERVAL || i == order_) {
          in_id = i - 1;
          flag_got_start = true;
        }
        same_occ_state_times = 0;
        flag_got_end_maybe = false; // terminate in advance
      } else if (!occ && last_occ) {
        out_id = i;
        flag_got_end_maybe = true;
        same_occ_state_times = 0;
      } else {
        ++same_occ_state_times;
      }

      if (flag_got_end_maybe &&
          (same_occ_state_times > ENOUGH_INTERVAL || (i == (int)init_points.cols() - order_))) {
        flag_got_end_maybe = false;
        flag_got_end = true;
      }

      last_occ = occ;

      if (flag_got_start && flag_got_end) {
        flag_got_start = false;
        flag_got_end = false;
        if (in_id >= 0 && out_id >= in_id && out_id < init_points.cols())
          segment_ids.push_back(std::pair<int, int>(in_id, out_id));
        else
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                      "Skip invalid collision segment: in_id=%d, out_id=%d", in_id, out_id);
      }
    }
  }

  /*** a star search ***/
  for (size_t i = 0; i < segment_ids.size(); ++i) {
    //cout << "in=" << in.transpose() << " out=" << out.transpose() << endl;
    Eigen::Vector3d in(init_points.col(segment_ids[i].first)),
        out(init_points.col(segment_ids[i].second));
    ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
    if (a_star_->deadlineReached())
      return false;
    if (ret == ASTAR_RET::SUCCESS) {
      vector<Eigen::Vector3d> path = a_star_->getPath();
      if (path.size() < 2) {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"), "A-star path has fewer than 2 points");
        return false;
      }
      a_star_paths.push_back(path);
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "Initial A-star guidance incomplete; continuing native rebound recovery");
      return false;
    }
  }

  /*** calculate bounds ***/
  int id_low_bound, id_up_bound;
  vector<std::pair<int, int>> bounds(segment_ids.size());
  for (size_t i = 0; i < segment_ids.size(); i++) {

    if (i == 0) // first segment
    {
      id_low_bound = order_;
      if (segment_ids.size() > 1) {
        id_up_bound = (int)(((segment_ids[0].second + segment_ids[1].first) - 1.0f) /
                            2); // id_up_bound : -1.0f fix()
      } else {
        id_up_bound = init_points.cols() - order_ - 1;
      }
    } else if (i == segment_ids.size() - 1) // last segment, i != 0 here
    {
      id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) /
                           2); // id_low_bound : +1.0f ceil()
      id_up_bound = init_points.cols() - order_ - 1;
    } else {
      id_low_bound = (int)(((segment_ids[i].first + segment_ids[i - 1].second) + 1.0f) /
                           2); // id_low_bound : +1.0f ceil()
      id_up_bound = (int)(((segment_ids[i].second + segment_ids[i + 1].first) - 1.0f) /
                          2); // id_up_bound : -1.0f fix()
    }

    bounds[i] = std::pair<int, int>(id_low_bound, id_up_bound);
  }

  // cout << "+++++++++" << endl;
  // for ( int j=0; j<bounds.size(); ++j )
  // {
  //   cout << bounds[j].first << "  " << bounds[j].second << endl;
  // }

  /*** Adjust segment length ***/
  vector<std::pair<int, int>> final_segment_ids(segment_ids.size());
  constexpr double MINIMUM_PERCENT =
      0.0; // Each segment is guaranteed to have sufficient points to generate sufficient thrust
  int minimum_points = round(init_points.cols() * MINIMUM_PERCENT), num_points;
  for (size_t i = 0; i < segment_ids.size(); i++) {
    /*** Adjust segment length ***/
    num_points = segment_ids[i].second - segment_ids[i].first + 1;
    //cout << "i = " << i << " first = " << segment_ids[i].first << " second = " << segment_ids[i].second << endl;
    if (num_points < minimum_points) {
      double add_points_each_side = (int)(((minimum_points - num_points) + 1.0f) / 2);

      final_segment_ids[i].first = segment_ids[i].first - add_points_each_side >= bounds[i].first
                                       ? segment_ids[i].first - add_points_each_side
                                       : bounds[i].first;

      final_segment_ids[i].second = segment_ids[i].second + add_points_each_side <= bounds[i].second
                                        ? segment_ids[i].second + add_points_each_side
                                        : bounds[i].second;
    } else {
      final_segment_ids[i].first = segment_ids[i].first;
      final_segment_ids[i].second = segment_ids[i].second;
    }

    //cout << "final:" << "i = " << i << " first = " << final_segment_ids[i].first << " second = " << final_segment_ids[i].second << endl;
  }

  /*** Assign data to each segment ***/
  for (size_t i = 0; i < segment_ids.size(); i++) {
    if (i >= a_star_paths.size() || a_star_paths[i].size() < 2) {
      RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                  "Skip invalid A-star path while assigning control point directions");
      continue;
    }

    // step 1
    for (int j = final_segment_ids[i].first; j <= final_segment_ids[i].second; ++j)
      cps_.flag_temp[j] = false;

    // step 2
    int got_intersection_id = -1;
    for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j) {
      Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)),
          intersection_point;
      const bool found_intersection = findReboundIntersection(
          cps_.points.col(j), ctrl_pts_law, a_star_paths[i], intersection_point);

      if (found_intersection) {
        double length = (intersection_point - cps_.points.col(j)).norm();
        if (length > 1e-5) {
          for (double a = length; a >= 0.0; a -= grid_map_->getResolution()) {
            Eigen::Vector3d sample_pt =
                (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
            double sample_yaw = estimateControlPointYaw(cps_.points, j);
            occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);

            if (occ || a < grid_map_->getResolution()) {
              if (occ)
                a += grid_map_->getResolution();
              cps_.base_point[j].push_back((a / length) * intersection_point +
                                           (1 - a / length) * cps_.points.col(j));
              cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
              cps_.flag_temp[j] = true;
              got_intersection_id = j;
              break;
            }
          }
        }
      }
    }

    /* Corner case: the segment length is too short. Here the control points may outside the A* path, leading to opposite gradient direction. So I have to take special care of it */
    if (segment_ids[i].second - segment_ids[i].first == 1) {
      Eigen::Vector3d ctrl_pts_law(cps_.points.col(segment_ids[i].second) -
                                   cps_.points.col(segment_ids[i].first)),
          intersection_point;
      Eigen::Vector3d middle_point =
          (cps_.points.col(segment_ids[i].second) + cps_.points.col(segment_ids[i].first)) / 2;
      int Astar_id = a_star_paths[i].size() / 2,
          last_Astar_id; // Let "Astar_id = id_of_the_most_far_away_Astar_point" will be better, but it needs more computation
      double val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law), last_val = val;
      while (Astar_id >= 0 && Astar_id < (int)a_star_paths[i].size()) {
        last_Astar_id = Astar_id;

        if (val >= 0)
          --Astar_id;
        else
          ++Astar_id;

        if (Astar_id < 0 || Astar_id >= (int)a_star_paths[i].size())
          break;

        val = (a_star_paths[i][Astar_id] - middle_point).dot(ctrl_pts_law);

        if (val * last_val <= 0 &&
            (abs(val) > 0 || abs(last_val) > 0)) // val = last_val = 0.0 is not allowed
        {
          const double denom =
              ctrl_pts_law.dot(a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]);
          if (std::abs(denom) < 1e-8)
            break;

          intersection_point =
              a_star_paths[i][Astar_id] +
              ((a_star_paths[i][Astar_id] - a_star_paths[i][last_Astar_id]) *
               (ctrl_pts_law.dot(middle_point - a_star_paths[i][Astar_id]) / denom) // = t
              );

          if ((intersection_point - middle_point).norm() > 0.01) // 1cm.
          {
            cps_.flag_temp[segment_ids[i].first] = true;
            cps_.base_point[segment_ids[i].first].push_back(cps_.points.col(segment_ids[i].first));
            cps_.direction[segment_ids[i].first].push_back(
                (intersection_point - middle_point).normalized());

            got_intersection_id = segment_ids[i].first;
          }
          break;
        }
      }
    }

    //step 3
    if (got_intersection_id >= 0) {
      for (int j = got_intersection_id + 1; j <= final_segment_ids[i].second; ++j)
        if (!cps_.flag_temp[j]) {
          cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
          cps_.direction[j].push_back(cps_.direction[j - 1].back());
        }

      for (int j = got_intersection_id - 1; j >= final_segment_ids[i].first; --j)
        if (!cps_.flag_temp[j]) {
          cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
          cps_.direction[j].push_back(cps_.direction[j + 1].back());
        }
    } else {
      // Just ignore, it does not matter ^_^.
      // ROS_ERROR("Failed to generate direction! segment_id=%d", i);
    }
  }

  return true;
}

int BsplineOptimizer::earlyExit(void *func_data, const double *x, const double *g, const double fx,
                                const double xnorm, const double gnorm, const double step, int n,
                                int k, int ls) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);
  // cout << "k=" << k << endl;
  // cout << "opt->flag_continue_to_optimize_=" << opt->flag_continue_to_optimize_ << endl;
  // Yield through the native L-BFGS progress callback so all its work
  // buffers are released before the next collision-monitor tick.
  if (opt->a_star_->deadlineReached())
    opt->force_stop_type_ = STOP_FOR_ERROR;
  return (opt->force_stop_type_ == STOP_FOR_ERROR || opt->force_stop_type_ == STOP_FOR_REBOUND);
}

double BsplineOptimizer::costFunctionRebound(void *func_data, const double *x, double *grad,
                                             const int n) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

  double cost;
  opt->combineCostRebound(x, grad, cost, n);

  opt->iter_num_ += 1;
  return cost;
}

double BsplineOptimizer::costFunctionRefine(void *func_data, const double *x, double *grad,
                                            const int n) {
  BsplineOptimizer *opt = reinterpret_cast<BsplineOptimizer *>(func_data);

  double cost;
  opt->combineCostRefine(x, grad, cost, n);

  opt->iter_num_ += 1;
  return cost;
}

void BsplineOptimizer::calcDistanceCostRebound(const Eigen::MatrixXd &q, double &cost,
                                               Eigen::MatrixXd &gradient, int iter_num,
                                               double smoothness_cost) {
  cost = 0.0;
  int end_idx = q.cols() - order_;
  double demarcation = cps_.clearance;
  double a = 3 * demarcation, b = -3 * pow(demarcation, 2), c = pow(demarcation, 3);

  force_stop_type_ = DONT_STOP;
  if (iter_num > 3 &&
      smoothness_cost / (cps_.size - 2 * order_) <
          0.1) // 0.1 is an experimental value that indicates the trajectory is smooth enough.
  {
    check_collision_and_rebound();
  }

  /*** calculate distance cost and gradient ***/
  for (auto i = order_; i < end_idx; ++i) {
    for (size_t j = 0; j < cps_.direction[i].size(); ++j) {
      double dist = (cps_.points.col(i) - cps_.base_point[i][j]).dot(cps_.direction[i][j]);
      double dist_err = cps_.clearance - dist;
      Eigen::Vector3d dist_grad = cps_.direction[i][j];

      if (dist_err < 0) {
        /* do nothing */
      } else if (dist_err < demarcation) {
        cost += pow(dist_err, 3);
        gradient.col(i) += -3.0 * dist_err * dist_err * dist_grad;
      } else {
        cost += a * dist_err * dist_err + b * dist_err + c;
        gradient.col(i) += -(2.0 * a * dist_err + b) * dist_grad;
      }
    }
  }
}

void BsplineOptimizer::calcFitnessCost(const Eigen::MatrixXd &q, double &cost,
                                       Eigen::MatrixXd &gradient) {

  cost = 0.0;

  int end_idx = q.cols() - order_;

  // def: f = |x*v|^2/a^2 + |x×v|^2/b^2
  double a2 = 25, b2 = 1;
  for (auto i = order_ - 1; i < end_idx + 1; ++i) {
    Eigen::Vector3d x = (q.col(i - 1) + 4 * q.col(i) + q.col(i + 1)) / 6.0 - ref_pts_[i - 1];
    Eigen::Vector3d v = (ref_pts_[i] - ref_pts_[i - 2]).normalized();

    double xdotv = x.dot(v);
    Eigen::Vector3d xcrossv = x.cross(v);

    double f = pow((xdotv), 2) / a2 + pow(xcrossv.norm(), 2) / b2;
    cost += f;

    Eigen::Matrix3d m;
    m << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
    Eigen::Vector3d df_dx = 2 * xdotv / a2 * v + 2 / b2 * m * xcrossv;

    gradient.col(i - 1) += df_dx / 6;
    gradient.col(i) += 4 * df_dx / 6;
    gradient.col(i + 1) += df_dx / 6;
  }
}

void BsplineOptimizer::calcSmoothnessCost(const Eigen::MatrixXd &q, double &cost,
                                          Eigen::MatrixXd &gradient,
                                          bool falg_use_jerk /* = true*/) {

  cost = 0.0;

  if (falg_use_jerk) {
    Eigen::Vector3d jerk, temp_j;

    for (int i = 0; i < q.cols() - 3; i++) {
      /* evaluate jerk */
      jerk = q.col(i + 3) - 3 * q.col(i + 2) + 3 * q.col(i + 1) - q.col(i);
      cost += jerk.squaredNorm();
      temp_j = 2.0 * jerk;
      /* jerk gradient */
      gradient.col(i + 0) += -temp_j;
      gradient.col(i + 1) += 3.0 * temp_j;
      gradient.col(i + 2) += -3.0 * temp_j;
      gradient.col(i + 3) += temp_j;
    }
  } else {
    Eigen::Vector3d acc, temp_acc;

    for (int i = 0; i < q.cols() - 2; i++) {
      /* evaluate acc */
      acc = q.col(i + 2) - 2 * q.col(i + 1) + q.col(i);
      cost += acc.squaredNorm();
      temp_acc = 2.0 * acc;
      /* acc gradient */
      gradient.col(i + 0) += temp_acc;
      gradient.col(i + 1) += -2.0 * temp_acc;
      gradient.col(i + 2) += temp_acc;
    }
  }
}

void BsplineOptimizer::calcFeasibilityCost(const Eigen::MatrixXd &q,
                                           double &cost,
                                           Eigen::MatrixXd &gradient) {

  cost = 0.0;
  // Preserve the upstream per-axis soft feasibility objective.
  // Execution vector-norm limits are checked separately before publication.
  double ts, ts_inv2;

  ts = bspline_interval_;
  ts_inv2 = 1 / ts / ts;

  /* velocity feasibility */
  for (int i = 0; i < q.cols() - 1; i++) {
    Eigen::Vector3d vi = (q.col(i + 1) - q.col(i)) / ts;

    for (int j = 0; j < 3; j++) {
      if (vi(j) > max_vel_) {
        cost += pow(vi(j) - max_vel_, 2) * ts_inv2;

        gradient(j, i + 0) += -2 * (vi(j) - max_vel_) / ts * ts_inv2;
        gradient(j, i + 1) += 2 * (vi(j) - max_vel_) / ts * ts_inv2;
      } else if (vi(j) < -max_vel_) {
        cost += pow(vi(j) + max_vel_, 2) * ts_inv2;

        gradient(j, i + 0) += -2 * (vi(j) + max_vel_) / ts * ts_inv2;
        gradient(j, i + 1) += 2 * (vi(j) + max_vel_) / ts * ts_inv2;
      }
    }
  }

  /* acceleration feasibility */
  for (int i = 0; i < q.cols() - 2; i++) {
    Eigen::Vector3d ai = (q.col(i + 2) - 2 * q.col(i + 1) + q.col(i)) * ts_inv2;

    for (int j = 0; j < 3; j++) {
      if (ai(j) > max_acc_) {
        cost += pow(ai(j) - max_acc_, 2);

        gradient(j, i + 0) += 2 * (ai(j) - max_acc_) * ts_inv2;
        gradient(j, i + 1) += -4 * (ai(j) - max_acc_) * ts_inv2;
        gradient(j, i + 2) += 2 * (ai(j) - max_acc_) * ts_inv2;
      } else if (ai(j) < -max_acc_) {
        cost += pow(ai(j) + max_acc_, 2);

        gradient(j, i + 0) += 2 * (ai(j) + max_acc_) * ts_inv2;
        gradient(j, i + 1) += -4 * (ai(j) + max_acc_) * ts_inv2;
        gradient(j, i + 2) += 2 * (ai(j) + max_acc_) * ts_inv2;
      }
    }
  }
}

bool BsplineOptimizer::check_collision_and_rebound(void) {

  int end_idx = cps_.size - order_;

  /*** Check and segment the initial trajectory according to obstacles ***/
  int in_id, out_id;
  vector<std::pair<int, int>> segment_ids;
  bool flag_new_obs_valid = false;
  int i_end = end_idx - (end_idx - order_) / 3;
  for (int i = order_ - 1; i <= i_end; ++i) {

    bool occ =
        grid_map_->getInflateOccupancy(cps_.points.col(i), estimateControlPointYaw(cps_.points, i));

    /*** check if the new collision will be valid ***/
    if (occ) {
      for (size_t k = 0; k < cps_.direction[i].size(); ++k) {
        cout.precision(2);
        if ((cps_.points.col(i) - cps_.base_point[i][k]).dot(cps_.direction[i][k]) <
            1 * grid_map_->getResolution()) // current point is outside all the collision_points.
        {
          occ = false; // Not really takes effect, just for better hunman understanding.
          break;
        }
      }
    }

    if (occ) {
      flag_new_obs_valid = true;

      int j;
      for (j = i - 1; j >= 0; --j) {
        occ = grid_map_->getInflateOccupancy(cps_.points.col(j),
                                             estimateControlPointYaw(cps_.points, j));
        if (!occ) {
          in_id = j;
          break;
        }
      }
      if (j < 0) // fail to get the obs free point
      {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "The robot is inside an obstacle");
        in_id = 0;
      }

      for (j = i + 1; j < cps_.size; ++j) {
        occ = grid_map_->getInflateOccupancy(cps_.points.col(j),
                                             estimateControlPointYaw(cps_.points, j));

        if (!occ) {
          out_id = j;
          break;
        }
      }
      if (j >= cps_.size) // fail to get the obs free point
      {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Trajectory terminal point is in an obstacle; skip this plan");

        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }

      i = j + 1;

      segment_ids.push_back(std::pair<int, int>(in_id, out_id));
    }
  }

  if (flag_new_obs_valid) {
    // A rebound restart is useful only if this pass changes the constraints.
    // Failed A* searches (or missing intersections) must not repeatedly reset
    // L-BFGS while leaving its collision objective unchanged.
    size_t constraints_before = 0;
    for (const auto &directions : cps_.direction)
      constraints_before += directions.size();
    vector<vector<Eigen::Vector3d>> a_star_paths;
    for (size_t i = 0; i < segment_ids.size(); ++i) {
      /*** a star search ***/
      Eigen::Vector3d in(cps_.points.col(segment_ids[i].first)),
          out(cps_.points.col(segment_ids[i].second));
      ASTAR_RET ret = a_star_->AstarSearch(grid_map_->getResolution(), in, out);
      if (a_star_->deadlineReached()) {
        force_stop_type_ = STOP_FOR_ERROR;
        return false;
      }
      if (ret == ASTAR_RET::SUCCESS) {
        vector<Eigen::Vector3d> path = a_star_->getPath();
        if (path.size() < 2) {
          RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                      "A-star path has fewer than 2 points; drop collision segment");
          segment_ids.erase(segment_ids.begin() + i);
          i--;
          continue;
        }
        a_star_paths.push_back(path);
      } else if (ret == ASTAR_RET::SEARCH_ERR && i + 1 < segment_ids.size()) {
        segment_ids[i].second = segment_ids[i + 1].second;
        segment_ids.erase(segment_ids.begin() + i + 1);
        --i;
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "A-star failed on a collision segment; merge it with the next segment");
      } else {
        RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "A-star error");
        segment_ids.erase(segment_ids.begin() + i);
        i--;
      }
    }

    /*** Assign parameters to each segment ***/
    for (size_t i = 0; i < segment_ids.size(); ++i) {
      if (i >= a_star_paths.size() || a_star_paths[i].size() < 2) {
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                    "Skip invalid A-star path while assigning rebound directions");
        continue;
      }

      // step 1
      for (int j = segment_ids[i].first; j <= segment_ids[i].second; ++j)
        cps_.flag_temp[j] = false;

      // step 2
      int got_intersection_id = -1;
      for (int j = segment_ids[i].first + 1; j < segment_ids[i].second; ++j) {
        Eigen::Vector3d ctrl_pts_law(cps_.points.col(j + 1) - cps_.points.col(j - 1)),
            intersection_point;
        const bool found_intersection = findReboundIntersection(
            cps_.points.col(j), ctrl_pts_law, a_star_paths[i], intersection_point);

        if (found_intersection) {
          double length = (intersection_point - cps_.points.col(j)).norm();
          if (length > 1e-5) {
            for (double a = length; a >= 0.0; a -= grid_map_->getResolution()) {
              Eigen::Vector3d sample_pt =
                  (a / length) * intersection_point + (1 - a / length) * cps_.points.col(j);
              double sample_yaw = estimateControlPointYaw(cps_.points, j);
              bool occ = grid_map_->getInflateOccupancy(sample_pt, sample_yaw);

              if (occ || a < grid_map_->getResolution()) {
                if (occ)
                  a += grid_map_->getResolution();
                cps_.base_point[j].push_back((a / length) * intersection_point +
                                             (1 - a / length) * cps_.points.col(j));
                cps_.direction[j].push_back((intersection_point - cps_.points.col(j)).normalized());
                cps_.flag_temp[j] = true;
                got_intersection_id = j;
                break;
              }
            }
          }
        }
      }

      //step 3
      if (got_intersection_id >= 0) {
        for (int j = got_intersection_id + 1; j <= segment_ids[i].second; ++j)
          if (!cps_.flag_temp[j]) {
            cps_.base_point[j].push_back(cps_.base_point[j - 1].back());
            cps_.direction[j].push_back(cps_.direction[j - 1].back());
          }

        for (int j = got_intersection_id - 1; j >= segment_ids[i].first; --j)
          if (!cps_.flag_temp[j]) {
            cps_.base_point[j].push_back(cps_.base_point[j + 1].back());
            cps_.direction[j].push_back(cps_.direction[j + 1].back());
          }
      } else
        RCLCPP_WARN(rclcpp::get_logger("bspline_opt"), "Failed to generate rebound direction");
    }

    size_t constraints_after = 0;
    for (const auto &directions : cps_.direction)
      constraints_after += directions.size();
    if (constraints_after == constraints_before) {
      // Keep the current L-BFGS history when its objective did not change.
      // Final spline collision validation still rejects unsafe solutions.
      force_stop_type_ = DONT_STOP;
      return false;
    }
    force_stop_type_ = STOP_FOR_REBOUND;
    return true;
  }

  return false;
}

bool BsplineOptimizer::BsplineOptimizeTrajRebound(Eigen::MatrixXd &optimal_points, double ts) {
  setBsplineInterval(ts);

  bool flag_success = rebound_optimize();

  optimal_points = cps_.points;

  return flag_success;
}

bool BsplineOptimizer::BsplineOptimizeTrajRefine(const Eigen::MatrixXd &init_points,
                                                 const double ts, Eigen::MatrixXd &optimal_points) {

  setControlPoints(init_points);
  setBsplineInterval(ts);
  if (constrain_initial_heading_)
    alignStationaryCubicHeading(cps_.points, ts, initial_yaw_);

  bool flag_success = refine_optimize();

  optimal_points = cps_.points;

  return flag_success;
}

bool BsplineOptimizer::rebound_optimize() {
  iter_num_ = 0;
  variable_start_index_ = order_ + (constrain_initial_heading_ ? 1 : 0);
  const int start_id = variable_start_index_;
  int end_id = this->cps_.size - order_;
  variable_num_ = 3 * (end_id - start_id);
  double final_cost;

  auto t0 = std::chrono::steady_clock::now();
  auto t1 = t0;
  auto t2 = t0;
  int restart_nums = 0, rebound_times = 0;
  ;
  bool flag_force_return, flag_occ, success;
  new_lambda2_ = lambda2_;
  constexpr int MAX_RESART_NUMS_SET = 3;
  do {
    /* ---------- prepare ---------- */
    min_cost_ = std::numeric_limits<double>::max();
    iter_num_ = 0;
    flag_force_return = false;
    flag_occ = false;
    success = false;

    double q[variable_num_];
    Eigen::Map<Eigen::Matrix3Xd>(q, 3, variable_num_ / 3) =
        cps_.points.middleCols(start_id, variable_num_ / 3).colwise() - cps_.points.col(0);

    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.g_epsilon = 0.01;

    /* ---------- optimize ---------- */
    t1 = std::chrono::steady_clock::now();
    int result =
        lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRebound,
                              NULL, BsplineOptimizer::earlyExit, this, &lbfgs_params);
    // A failed line search restores q, but does not rerun the cost callback.
    // Use the returned iterate, not the callback's last rejected trial point.
    setRelativeControlPoints(q, variable_num_);
    if (a_star_->deadlineReached())
      return false;
    t2 = std::chrono::steady_clock::now();
    double time_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
    double total_time_ms = std::chrono::duration<double, std::milli>(t2 - t0).count();

    /* ---------- success temporary, check collision again ---------- */
    if (result == lbfgs::LBFGS_CONVERGENCE || result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
        result == lbfgs::LBFGS_ALREADY_MINIMIZED || result == lbfgs::LBFGS_STOP) {
      //ROS_WARN("Solver error in planning!, return = %s", lbfgs::lbfgs_strerror(result));
      flag_force_return = false;

      nav_trajectory::UniformBspline traj =
          nav_trajectory::UniformBspline(cps_.points, 3, bspline_interval_);
      double tm, tmp;
      traj.getTimeSpan(tm, tmp);
      const double t_step = collisionTimeStep(traj.getDerivative().getControlPoint(), tmp - tm,
                                              grid_map_->getResolution());
      auto velocity = traj.getDerivative();
      const int samples = std::max(1, static_cast<int>(std::ceil((tmp - tm) * (2.0 / 3.0) / t_step)));
      for (int sample = 0; sample <= samples; ++sample)
      {
        const double t = (tmp - tm) * (2.0 / 3.0) * sample / samples;
        Eigen::Vector3d pos = traj.evaluateDeBoorT(t);
        const double yaw = collisionTangentYaw(velocity.evaluateDeBoorT(t), initial_yaw_);
        flag_occ = grid_map_->getInflateOccupancy(pos, yaw);
        if (flag_occ) {
          //cout << "hit_obs, t=" << t << " P=" << traj.evaluateDeBoorT(t).transpose() << endl;

          if (t <= bspline_interval_) // First 3 control points in obstacles!
          {
            cout << cps_.points.col(1).transpose() << "\n"
                 << cps_.points.col(2).transpose() << "\n"
                 << cps_.points.col(3).transpose() << "\n"
                 << cps_.points.col(4).transpose() << endl;
            RCLCPP_WARN(rclcpp::get_logger("bspline_opt"),
                        "First three control points are in obstacles; t=%f, position=[%.4f %.4f %.4f], checked_yaw=%.4f", t,
                        pos.x(), pos.y(), pos.z(), yaw);
            return false;
          }

          break;
        }
      }

      if (!flag_occ) {
        printf("\033[32miter(+1)=%d,time(ms)=%5.3f,total_t(ms)=%5.3f,cost=%5.3f\033[0m\n",
               iter_num_, time_ms, total_time_ms, final_cost);
        success = true;
      } else // restart
      {
        restart_nums++;
        std::vector<std::vector<Eigen::Vector3d>> rebound_paths;
        // Upstream retries optimization after this guidance attempt, even if
        // A* could not initialize every segment. Preserve that recovery path.
        initControlPoints(cps_.points, false, rebound_paths);
        new_lambda2_ *= 2;

        printf("\033[32miter(+1)=%d,time(ms)=%5.3f,keep optimizing\033[0m\n", iter_num_, time_ms);
      }
    } else if (result == lbfgs::LBFGSERR_CANCELED) {
      flag_force_return = true;
      rebound_times++;
      cout << "iter=" << iter_num_ << ",time(ms)=" << time_ms << ",rebound." << endl;
    } else {
      RCLCPP_WARN(rclcpp::get_logger("bspline_opt"), "Solver error. Return=%d, %s; skip this plan",
                  result, lbfgs::lbfgs_strerror(result));
      // while (ros::ok());
    }

  } while ((flag_occ && restart_nums < MAX_RESART_NUMS_SET) ||
           (flag_force_return && force_stop_type_ == STOP_FOR_REBOUND && rebound_times <= 20));

  return success;
}

bool BsplineOptimizer::refine_optimize() {
  iter_num_ = 0;
  variable_start_index_ = order_ + (constrain_initial_heading_ ? 1 : 0);
  const int start_id = variable_start_index_;
  int end_id = this->cps_.points.cols() - order_;
  variable_num_ = 3 * (end_id - start_id);

  double q[variable_num_];
  double final_cost;

  Eigen::Map<Eigen::Matrix3Xd>(q, 3, variable_num_ / 3) =
        cps_.points.middleCols(start_id, variable_num_ / 3).colwise() - cps_.points.col(0);

  double origin_lambda4 = lambda4_;
  bool flag_safe = true;
  int iter_count = 0;
  do {
    lbfgs::lbfgs_parameter_t lbfgs_params;
    lbfgs::lbfgs_load_default_parameters(&lbfgs_params);
    lbfgs_params.mem_size = 16;
    lbfgs_params.max_iterations = 200;
    lbfgs_params.g_epsilon = 0.001;

    int result =
        lbfgs::lbfgs_optimize(variable_num_, q, &final_cost, BsplineOptimizer::costFunctionRefine,
                              NULL, NULL, this, &lbfgs_params);
    // Keep the control-point cache consistent with L-BFGS rollback as above.
    setRelativeControlPoints(q, variable_num_);
    if (result == lbfgs::LBFGS_CONVERGENCE || result == lbfgs::LBFGSERR_MAXIMUMITERATION ||
        result == lbfgs::LBFGS_ALREADY_MINIMIZED || result == lbfgs::LBFGS_STOP) {
      //pass
    } else {
      RCLCPP_ERROR(rclcpp::get_logger("bspline_opt"), "Solver error while refining: return=%d, %s",
                   result, lbfgs::lbfgs_strerror(result));
    }

    nav_trajectory::UniformBspline traj =
        nav_trajectory::UniformBspline(cps_.points, 3, bspline_interval_);
    double tm, tmp;
    traj.getTimeSpan(tm, tmp);
    const double t_step = collisionTimeStep(traj.getDerivative().getControlPoint(), tmp - tm,
                                            grid_map_->getResolution());
    auto velocity = traj.getDerivative();
    const int samples = std::max(1, static_cast<int>(std::ceil((tmp - tm) * (2.0 / 3.0) / t_step)));
    for (int sample = 0; sample <= samples; ++sample) {
      const double t = (tmp - tm) * (2.0 / 3.0) * sample / samples;
      Eigen::Vector3d pos = traj.evaluateDeBoorT(t);
      if (grid_map_->getInflateOccupancy(
              pos, collisionTangentYaw(velocity.evaluateDeBoorT(t), initial_yaw_))) {
        // cout << "Refined traj hit_obs, t=" << t << " P=" << traj.evaluateDeBoorT(t).transpose() << endl;

        Eigen::MatrixXd ref_pts(ref_pts_.size(), 3);
        for (size_t i = 0; i < ref_pts_.size(); i++) {
          ref_pts.row(i) = ref_pts_[i].transpose();
        }

        flag_safe = false;
        break;
      }
    }

    if (!flag_safe)
      lambda4_ *= 2;

    iter_count++;
  } while (!flag_safe && iter_count <= 0);

  lambda4_ = origin_lambda4;

  //cout << "iter_num_=" << iter_num_ << endl;

  return flag_safe;
}

// L-BFGS scales its convergence tolerance by the norm of its variables.
// Express them relative to the fixed first control so a translated map gives
// the same tolerance. All geometry and collision queries stay in map coordinates.
void BsplineOptimizer::setRelativeControlPoints(const double *x, int n) {
  cps_.points.middleCols(variable_start_index_, n / 3) =
      Eigen::Map<const Eigen::Matrix3Xd>(x, 3, n / 3).colwise() + cps_.points.col(0);
}

void BsplineOptimizer::combineCostRebound(const double *x, double *grad, double &f_combine,
                                          const int n) {

  setRelativeControlPoints(x, n);

  /* ---------- evaluate cost and gradient ---------- */
  double f_smoothness, f_distance, f_feasibility;

  auto &g_smoothness = gradient_smoothness_;
  auto &g_distance = gradient_obstacle_or_fitness_;
  auto &g_feasibility = gradient_feasibility_;
  g_smoothness.setZero(3, cps_.size);
  g_distance.setZero(3, cps_.size);
  g_feasibility.setZero(3, cps_.size);

  calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
  calcDistanceCostRebound(cps_.points, f_distance, g_distance, iter_num_, f_smoothness);
  calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

  f_combine = lambda1_ * f_smoothness + new_lambda2_ * f_distance + lambda3_ * f_feasibility;
  //printf("origin %f %f %f %f\n", f_smoothness, f_distance, f_feasibility, f_combine);

  auto &grad_3D = gradient_combined_;
  grad_3D =
      lambda1_ * g_smoothness + new_lambda2_ * g_distance + lambda3_ * g_feasibility;
  grad_3D.row(2).setZero();
  memcpy(grad, grad_3D.data() + 3 * variable_start_index_, n * sizeof(grad[0]));
}

void BsplineOptimizer::combineCostRefine(const double *x, double *grad, double &f_combine,
                                         const int n) {

  setRelativeControlPoints(x, n);

  /* ---------- evaluate cost and gradient ---------- */
  double f_smoothness, f_fitness, f_feasibility;

  auto &g_smoothness = gradient_smoothness_;
  auto &g_fitness = gradient_obstacle_or_fitness_;
  auto &g_feasibility = gradient_feasibility_;
  g_smoothness.setZero(3, cps_.points.cols());
  g_fitness.setZero(3, cps_.points.cols());
  g_feasibility.setZero(3, cps_.points.cols());

  //time_satrt = ros::Time::now();

  calcSmoothnessCost(cps_.points, f_smoothness, g_smoothness);
  calcFitnessCost(cps_.points, f_fitness, g_fitness);
  calcFeasibilityCost(cps_.points, f_feasibility, g_feasibility);

  /* ---------- convert to solver format...---------- */
  f_combine = lambda1_ * f_smoothness + lambda4_ * f_fitness + lambda3_ * f_feasibility;
  // printf("origin %f %f %f %f\n", f_smoothness, f_fitness, f_feasibility, f_combine);

  auto &grad_3D = gradient_combined_;
  grad_3D =
      lambda1_ * g_smoothness + lambda4_ * g_fitness + lambda3_ * g_feasibility;
  grad_3D.row(2).setZero();
  memcpy(grad, grad_3D.data() + 3 * variable_start_index_, n * sizeof(grad[0]));
}

} // namespace scan_planner
