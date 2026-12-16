#include <fstream>
#include <iomanip>
#include <scan_planner_go2/planner_manager.h>
#include <scan_planner_go2/terrain_reference.h>
#include <scan_planner_go2/spline_boundary.h>
#include <scan_planner_go2/execution_limits.h>
#include <bspline_opt/collision_sampling.h>
#include <chrono>
#include <thread>

namespace scan_planner {
namespace {
double diagnosticHorizontalLength(nav_trajectory::UniformBspline spline) {
  const double duration = spline.getTimeSum();
  const int samples = std::max(1, static_cast<int>(std::ceil(duration / 0.02)));
  Eigen::Vector3d previous = spline.evaluateDeBoorT(0.0);
  double length = 0.0;
  for (int i = 1; i <= samples; ++i) {
    const Eigen::Vector3d point = spline.evaluateDeBoorT(duration * i / samples);
    length += (point - previous).head<2>().norm();
    previous = point;
  }
  return length;
}

void applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z,
                           const double target_z) {
  if (points.empty())
    return;

  if (points.size() == 1) {
    points.front()(2) = start_z;
    return;
  }

  std::vector<double> accumulated_xy_length(points.size(), 0.0);
  for (size_t i = 1; i < points.size(); ++i) {
    accumulated_xy_length[i] =
        accumulated_xy_length[i - 1] + (points[i].head<2>() - points[i - 1].head<2>()).norm();
  }

  const double total_xy_length = accumulated_xy_length.back();
  for (size_t i = 0; i < points.size(); ++i) {
    const double ratio = total_xy_length > 1e-6
                             ? accumulated_xy_length[i] / total_xy_length
                             : static_cast<double>(i) / static_cast<double>(points.size() - 1);
    points[i](2) = start_z + ratio * (target_z - start_z);
  }

  points.front()(2) = start_z;
  points.back()(2) = target_z;
}
} // namespace

// SECTION interfaces for setup and query

SCANPlannerManager::SCANPlannerManager() {}

SCANPlannerManager::~SCANPlannerManager() {
  std::cout << "des manager" << std::endl;
}

void SCANPlannerManager::recordTerminalMap() const {
  if (debug_spline_stages_file_.empty())
    return;
  const std::string path = debug_spline_stages_file_ + ".terminal.attempt" +
                           std::to_string(diagnostic_attempt_) + ".collision.txt";
  if (!grid_map_->saveCollisionSnapshot(path))
    RCLCPP_WARN(node_->get_logger(), "Cannot save terminal collision snapshot");
}

void SCANPlannerManager::recordSplineStage(const char *stage, const Eigen::MatrixXd &points,
                                          double interval) {
  if (debug_spline_stages_file_.empty())
    return;
  std::ofstream file(debug_spline_stages_file_, std::ios::app);
  if (!file) {
    RCLCPP_WARN_ONCE(node_->get_logger(), "Cannot open spline diagnostic output");
    return;
  }
  file << std::setprecision(17) << "{\"attempt\":" << diagnostic_attempt_
       << ",\"stamp\":" << node_->now().seconds() << ",\"stage\":\"" << stage
       << "\",\"interval\":" << interval << ",\"controls\":[";
  for (int i = 0; i < points.cols(); ++i) {
    if (i) file << ',';
    file << '[' << points(0, i) << ',' << points(1, i) << ',' << points(2, i) << ']';
  }
  file << "]}\n";
}

void SCANPlannerManager::recordDetourSnapshot(
    nav_trajectory::UniformBspline &pos, double ts, const Eigen::Vector3d &start_pt,
    const Eigen::Vector3d &local_target_pt, double start_yaw,
    const std::vector<Eigen::Vector3d> &start_end_derivatives, bool force) {
  // Opt-in capture; repeated failure captures are exponentially spaced to
  // bound diagnostic I/O. No acceptance or recovery decision depends on it.
  const bool failure_capture = force &&
      continuous_failures_count_ >= diagnostic_next_failure_snapshot_;
  if (!debug_spline_stages_file_.empty() &&
      (!diagnostic_snapshot_saved_ || failure_capture)) {
    const Eigen::Vector2d chord = local_target_pt.head<2>() - start_pt.head<2>();
    if (chord.norm() > 0.1) {
      const Eigen::Vector2d direction = chord.normalized();
      double backward = 0.0;
      double horizontal_length = 0.0;
      Eigen::Vector3d previous = pos.evaluateDeBoorT(0.0);
      for (int i = 1; i <= 400; ++i) {
        const Eigen::Vector3d current = pos.evaluateDeBoorT(pos.getTimeSum() * i / 400.0);
        backward += std::max(0.0, -(current - previous).head<2>().dot(direction));
        horizontal_length += (current - previous).head<2>().norm();
        previous = current;
      }
      if (force || backward > 0.15 || horizontal_length > 1.5 * chord.norm()) {
        const std::string snapshot_path = debug_spline_stages_file_ +
            ".attempt" + std::to_string(diagnostic_attempt_);
        recordSplineStage(force ? "repeated_failure_snapshot" : "detour_final",
                          pos.getControlPoint(), ts);
        Eigen::Vector3d origin, size;
        grid_map_->getRegion(origin, size);
        const double resolution = grid_map_->getResolution();
        std::ofstream metadata(snapshot_path + ".snapshot.txt");
        metadata << std::setprecision(17) << diagnostic_attempt_ << ' ' << backward << '\n'
                 << origin.transpose() << '\n' << size.transpose() << '\n'
                 << resolution << '\n' << start_pt.transpose() << '\n'
                 << start_yaw << '\n';
        for (const auto &derivative : start_end_derivatives)
          metadata << derivative.transpose() << '\n';
        std::ofstream occupancy(snapshot_path + ".occupancy.xyz");
        occupancy << std::setprecision(17);
        const Eigen::Vector3i counts = (size / resolution).array().round().cast<int>();
        for (int x = 0; x < counts.x(); ++x)
          for (int y = 0; y < counts.y(); ++y)
            for (int z = 0; z < counts.z(); ++z) {
              const Eigen::Vector3d point = origin + resolution *
                  (Eigen::Vector3d(x, y, z) + Eigen::Vector3d::Constant(0.5));
              if (grid_map_->getOccupancy(point) == 1)
                occupancy << point.transpose() << '\n';
            }
        diagnostic_snapshot_saved_ = grid_map_->saveCollisionSnapshot(
            snapshot_path + ".collision.txt");
        if (failure_capture)
          diagnostic_next_failure_snapshot_ = 2 * continuous_failures_count_;
        if (!diagnostic_snapshot_saved_)
          RCLCPP_WARN(node_->get_logger(), "Cannot save exact collision snapshot");
      }
    }
  }

}

void SCANPlannerManager::initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis) {
  node_ = node;
  /* read algorithm parameters */
  const auto get_double = [node](const std::string &name, double default_value) {
    if (!node->has_parameter(name))
      node->declare_parameter<double>(name, default_value);
    return node->get_parameter(name).as_double();
  };
  pp_.max_vel_ = get_double("manager.max_vel", -1.0);
  pp_.max_acc_ = get_double("manager.max_acc", -1.0);
  pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
  pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
  pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
  pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
  pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);
  terrain_reference_ = node->declare_parameter<bool>("manager.terrain_reference", false);
  debug_direct_segment_ = node->declare_parameter<bool>("manager.debug_direct_segment", false);
  debug_spline_stages_file_ =
      node->declare_parameter<std::string>("manager.debug_spline_stages_file", "");
  body_height_ = get_double("grid_map.body_height", 0.3);
  max_step_height_ = get_double("manager.max_step_height", 0.2);
  footprint_radius_ = get_double("grid_map.double_cylinder_radius", 0.25);
  footprint_offset_ = get_double("grid_map.double_cylinder_offset", 0.18);
  inflation_up_ = get_double("grid_map.obstacles_inflation_z_up", 0.1);

  local_data_.traj_id_ = 0;
  grid_map_.reset(new GridMap);
  grid_map_->initMap(node_);

  bspline_optimizer_rebound_.reset(new BsplineOptimizer);
  bspline_optimizer_rebound_->setParam(node_);
  bspline_optimizer_rebound_->setEnvironment(grid_map_);
  bspline_optimizer_rebound_->a_star_.reset(new AStar);
  bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
  bspline_optimizer_rebound_->a_star_->setDebugSnapshotPath(
      node->declare_parameter<std::string>("manager.debug_astar_snapshot_path", ""));

  visualization_ = vis;
}

// !SECTION

// SECTION rebond replanning

bool SCANPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                       Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                       Eigen::Vector3d local_target_vel, bool flag_polyInit,
                                       bool flag_randomPolyTraj, double start_yaw) {
  bspline_optimizer_rebound_->setInitialYaw(start_yaw);
  ++diagnostic_attempt_;
  const auto attempt_start = std::chrono::steady_clock::now();
  auto phase_start = attempt_start;
  auto report_phase = [&](const char *phase) {
    const auto now = std::chrono::steady_clock::now();
    if (debug_direct_segment_) {
      RCLCPP_INFO(node_->get_logger(),
                  "Planning timing: attempt=%d phase=%s elapsed_ms=%.3f total_ms=%.3f",
                  static_cast<int>(diagnostic_attempt_), phase,
                  std::chrono::duration<double, std::milli>(now - phase_start).count(),
                  std::chrono::duration<double, std::milli>(now - attempt_start).count());
    }
    phase_start = now;
  };

  static int count = 0;
  std::cout << endl
            << "[rebo replan]: -------------------------------------" << count++ << std::endl;
  cout.precision(3);
  cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose()
       << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose() << endl;

  if ((start_pt - local_target_pt).norm() < 0.2) {
    cout << "Close to goal" << endl;
    continuous_failures_count_++;
    return false;
  }

  auto t_start = std::chrono::steady_clock::now();
  double t_init = 0.0, t_opt = 0.0, t_refine = 0.0;

  /*** STEP 1: INIT ***/
  double ts = initialSplineInterval((start_pt - local_target_pt).norm(),
                                    pp_.ctrl_pt_dist, pp_.max_vel_);
  vector<Eigen::Vector3d> point_set, start_end_derivatives;
  static bool flag_first_call = true, flag_force_polynomial = false;
  bool flag_regenerate = false;
  do {
    point_set.clear();
    start_end_derivatives.clear();
    flag_regenerate = false;

    if (flag_first_call || flag_polyInit ||
        flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
    {
      flag_first_call = false;
      flag_force_polynomial = false;

      PolynomialTraj gl_traj;

      double dist = (start_pt - local_target_pt).norm();
      double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist
                        ? sqrt(dist / pp_.max_acc_)
                        : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ +
                              2 * pp_.max_vel_ / pp_.max_acc_;

      if (!flag_randomPolyTraj) {
        gl_traj =
            PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt,
                                                 local_target_vel, Eigen::Vector3d::Zero(), time);
      } else {
        Eigen::Vector3d horizon_dir =
            ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
        Eigen::Vector3d vertical_dir =
            ((start_pt - local_target_pt).cross(horizon_dir)).normalized();
        Eigen::Vector3d random_inserted_pt =
            (start_pt + local_target_pt) / 2 +
            (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() *
                horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989) +
            (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() *
                vertical_dir * 0.4 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
        Eigen::MatrixXd pos(3, 3);
        pos.col(0) = start_pt;
        pos.col(1) = random_inserted_pt;
        pos.col(2) = local_target_pt;
        Eigen::VectorXd t(2);
        t(0) = t(1) = time / 2;
        gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc,
                                              Eigen::Vector3d::Zero(), t);
      }

      double t;
      bool flag_too_far;
      ts *= 1.5; // ts will be divided by 1.5 in the next
      do {
        ts /= 1.5;
        point_set.clear();
        flag_too_far = false;
        Eigen::Vector3d last_pt = gl_traj.evaluate(0);
        for (t = 0; t < time; t += ts) {
          Eigen::Vector3d pt = gl_traj.evaluate(t);
          if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5) {
            flag_too_far = true;
            break;
          }
          last_pt = pt;
          point_set.push_back(pt);
        }
      } while (flag_too_far ||
               point_set.size() < 7); // To make sure the initial path has enough points.
      t -= ts;
      start_end_derivatives.push_back(gl_traj.evaluateVel(0));
      start_end_derivatives.push_back(local_target_vel);
      start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
      start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
    } else // Initial path generated from previous trajectory.
    {

      double t;
      double t_cur = (node_->now() - local_data_.start_time_).seconds();

      vector<double> pseudo_arc_length;
      vector<Eigen::Vector3d> segment_point;
      pseudo_arc_length.push_back(0.0);
      for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts) {
        segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
        if (t > t_cur) {
          pseudo_arc_length.push_back(
              (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
              pseudo_arc_length.back());
        }
      }
      t -= ts;

      double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() /
                         pp_.max_vel_ * 2;
      if (poly_time > ts) {
        PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(
            local_data_.position_traj_.evaluateDeBoorT(t),
            local_data_.velocity_traj_.evaluateDeBoorT(t),
            local_data_.acceleration_traj_.evaluateDeBoorT(t), local_target_pt, local_target_vel,
            Eigen::Vector3d::Zero(), poly_time);

        for (t = ts; t < poly_time; t += ts) {
          if (!pseudo_arc_length.empty()) {
            segment_point.push_back(gl_traj.evaluate(t));
            pseudo_arc_length.push_back(
                (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
                pseudo_arc_length.back());
          } else {
            RCLCPP_ERROR(node_->get_logger(), "pseudo_arc_length is empty; aborting replan");
            continuous_failures_count_++;
            return false;
          }
        }
      }

      double sample_length = 0;
      double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
      size_t id = 0;
      do {
        cps_dist /= 1.5;
        point_set.clear();
        sample_length = 0;
        id = 0;
        while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back()) {
          if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1]) {
            point_set.push_back(
                (sample_length - pseudo_arc_length[id]) /
                    (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                (pseudo_arc_length[id + 1] - sample_length) /
                    (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
            sample_length += cps_dist;
          } else
            id++;
        }
        point_set.push_back(local_target_pt);
      } while (point_set.size() <
               7); // If the start point is very close to end point, this will help

      start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
      start_end_derivatives.push_back(local_target_vel);
      start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
      start_end_derivatives.push_back(Eigen::Vector3d::Zero());

      if (point_set.size() >
          pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3) // The initial path is abnormally too long!
      {
        flag_force_polynomial = true;
        flag_regenerate = true;
      }
    }
  } while (flag_regenerate);

  applyLinearZReference(point_set, start_pt(2), local_target_pt(2));
  if (terrain_reference_)
    fitTerrainReference(
        point_set, grid_map_->getResolution(), body_height_, max_step_height_,
        [this](const Eigen::Vector3d &p) { return grid_map_->getOccupancy(p); }, footprint_radius_,
        footprint_offset_, inflation_up_);

  if (debug_direct_segment_) {
    const Eigen::Vector3d delta = local_target_pt - start_pt;
    const double yaw = std::atan2(delta.y(), delta.x());
    const int samples = std::max(1, static_cast<int>(
        std::ceil(delta.norm() / (0.5 * grid_map_->getResolution()))));
    int occupied = 0, outside = 0;
    Eigen::Vector3d first_hit = Eigen::Vector3d::Zero();
    for (int i = 0; i <= samples; ++i) {
      const Eigen::Vector3d point = start_pt + delta * (static_cast<double>(i) / samples);
      const int state = grid_map_->getInflateOccupancy(point, yaw);
      if (state > 0) {
        if (occupied == 0)
          first_hit = point;
        ++occupied;
      } else if (state < 0) {
        ++outside;
      }
    }
    // Keep seed boundary conditions in the same attempt as the collision
    // diagnostic, so replay analysis can separate inherited curvature from
    // the displacement introduced by rebound optimization.
    RCLCPP_INFO(node_->get_logger(),
                "Seed-boundary diagnostic: random=%d velocity=[%.6f %.6f %.6f] "
                "acceleration=[%.6f %.6f %.6f] target_velocity=[%.6f %.6f %.6f]",
                static_cast<int>(flag_randomPolyTraj), start_vel.x(), start_vel.y(),
                start_vel.z(), start_acc.x(), start_acc.y(), start_acc.z(),
                local_target_vel.x(), local_target_vel.y(), local_target_vel.z());
    double seed_length = 0.0;
    for (size_t i = 1; i < point_set.size(); ++i)
      seed_length += (point_set[i] - point_set[i - 1]).norm();
    RCLCPP_INFO(node_->get_logger(),
                "Direct-segment diagnostic: occupied=%d outside=%d samples=%d "
                "first_hit=[%.4f %.4f %.4f] yaw=%.4f chord=%.4f seed_length=%.4f "
                "start_actual_yaw=%.4f start_actual_occupancy=%d start_chord_occupancy=%d",
                occupied, outside, samples + 1, first_hit.x(), first_hit.y(), first_hit.z(),
                yaw, delta.norm(), seed_length, start_yaw,
                grid_map_->getInflateOccupancy(start_pt, start_yaw),
                grid_map_->getInflateOccupancy(start_pt, yaw));
  }

  Eigen::MatrixXd ctrl_pts;
  nav_trajectory::UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives,
                                                        ctrl_pts);
  recordSplineStage("parameterized", ctrl_pts, ts);
  enforceCubicStartState(ctrl_pts, ts, point_set.front(),
                         start_end_derivatives[0], start_end_derivatives[2]);
  bspline_optimizer_rebound_->setInitialHeadingConstraint(
      alignStationaryCubicHeading(ctrl_pts, ts, start_yaw));
  recordSplineStage("initial", ctrl_pts, ts);
  const double diagnostic_initial_length = debug_direct_segment_
      ? diagnosticHorizontalLength(nav_trajectory::UniformBspline(ctrl_pts, 3, ts)) : 0.0;

  report_phase("seed");
  vector<vector<Eigen::Vector3d>> a_star_paths;
  // Upstream continues into rebound optimization even when initial A* guidance
  // is incomplete. The optimizer can discover/rebuild collision constraints;
  // its final collision and feasibility checks still decide plan acceptance.
  const bool initial_guidance_complete =
      bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true, a_star_paths);

  if (bspline_optimizer_rebound_->a_star_->deadlineReached()) {
    recordSplineStage("replan_yield", ctrl_pts, ts);
    return false;
  }
  report_phase("initial_astar");
  t_init = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

  static int vis_id = 0;
  visualization_->displayInitPathList(point_set, 0.2, 0);
  visualization_->displayAStarList(a_star_paths, vis_id);

  t_start = std::chrono::steady_clock::now();

  /*** STEP 2: OPTIMIZE ***/
  bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
  if (bspline_optimizer_rebound_->a_star_->deadlineReached()) {
    recordSplineStage("replan_yield", ctrl_pts, ts);
    return false;
  }
  report_phase(flag_step_1_success ? "rebound_ok" : "rebound_failed");
  recordSplineStage(flag_step_1_success ? "rebound_ok" : "rebound_failed", ctrl_pts, ts);
  cout << "first_optimize_step_success=" << flag_step_1_success << endl;
  if (!initial_guidance_complete && flag_step_1_success)
    RCLCPP_INFO(rclcpp::get_logger("planner_manager"), "Native rebound recovered incomplete initial A-star guidance");
  if (!flag_step_1_success) {
    if (!debug_spline_stages_file_.empty() && continuous_failures_count_ >= 20) {
      nav_trajectory::UniformBspline failed_candidate(ctrl_pts, 3, ts);
      recordDetourSnapshot(failed_candidate, ts, start_pt, local_target_pt, start_yaw,
                           start_end_derivatives, true);
    }
    // visualization_->displayOptimalList( ctrl_pts, vis_id );
    continuous_failures_count_++;
    return false;
  }
  //visualization_->displayOptimalList( ctrl_pts, vis_id );

  t_opt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
  t_start = std::chrono::steady_clock::now();

  /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
  nav_trajectory::UniformBspline pos = nav_trajectory::UniformBspline(ctrl_pts, 3, ts);
  const double diagnostic_rebound_length = debug_direct_segment_
      ? diagnosticHorizontalLength(pos) : 0.0;
  bool flag_step_2_success = true;
  bool collision_free_prefix = false;
  // Keep native refinement, then enforce the controller's horizontal limits.
  // Per-axis optimizer tolerances must not exceed the controller's hard caps.
  for (int attempt = 0; attempt < 3; ++attempt) {
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);
    double ratio = 1.0;
    const bool native_feasible = pos.checkFeasibility(ratio, false);
    ratio = std::max({native_feasible ? 1.0 : ratio,
                      maximumPlanarSplineSpeed(pos) / pp_.max_vel_,
                      std::sqrt(maximumPlanarSplineAcceleration(pos) / pp_.max_acc_)});
    if (ratio <= 1.0 + 1e-6) break;
    ratio = std::min(ratio, 1.5);
    cout << "Need to reallocate time." << endl;

    Eigen::MatrixXd optimal_control_points;
    flag_step_2_success =
        refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
    if (flag_step_2_success)
      pos = nav_trajectory::UniformBspline(optimal_control_points, 3, ts);
    else
      break;
  }

  report_phase(flag_step_2_success ? "refine_ok" : "refine_failed");
  if (flag_step_2_success) {
    flag_step_2_success = retimeToPlanarExecutionLimits(pos, pp_.max_vel_, pp_.max_acc_);
    report_phase(flag_step_2_success ? "retime_ok" : "retime_failed");
    ts = pos.getInterval();
    if (flag_step_2_success) {
      auto velocity = pos.getDerivative();
      const double duration = pos.getTimeSum();
      const double step = collisionTimeStep(velocity.getControlPoint(), duration,
                                            grid_map_->getResolution());
      const int samples = std::max(1, static_cast<int>(std::ceil(duration / step)));
      for (int i = 0; i <= samples; ++i) {
        const double t = duration * i / samples;
        if (grid_map_->getInflateOccupancy(pos.evaluateDeBoorT(t),
                collisionTangentYaw(velocity.evaluateDeBoorT(t), start_yaw))) {
          // Native SCAN optimizes/checks the near 2/3 and relies on replanning
          // for the tail. Preserve that behavior, but never send a colliding
          // unchecked tail to a controller that can execute to plan expiry.
          flag_step_2_success = t >= duration * (2.0 / 3.0) &&
              retainUniformCubicPrefix(pos, t);
          if (flag_step_2_success) {
            const double end = pos.getTimeSum();
            flag_step_2_success = grid_map_->getInflateOccupancy(
                pos.evaluateDeBoorT(end),
                collisionTangentYaw(pos.getDerivative().evaluateDeBoorT(end), start_yaw)) == 0;
            collision_free_prefix = flag_step_2_success;
            recordSplineStage("collision_free_prefix", pos.getControlPoint(), ts);
          }
          break;
        }
      }
    }
    report_phase(flag_step_2_success ? "collision_ok" : "collision_failed");
    recordSplineStage(flag_step_2_success ? "execution_ok" : "execution_failed",
                      pos.getControlPoint(), ts);
  }
  if (!flag_step_2_success || !checkDynamicFeasibility(pos)) {
    if (!debug_spline_stages_file_.empty() && continuous_failures_count_ >= 20)
      recordDetourSnapshot(pos, ts, start_pt, local_target_pt, start_yaw,
                           start_end_derivatives, true);
    printf(
        "\033[33mThis refined trajectory is unsafe or dynamically infeasible. Skip publishing it.\033[0m\n");
    continuous_failures_count_++;
    return false;
  }

  t_refine = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

  if (debug_direct_segment_) {
    RCLCPP_INFO(node_->get_logger(),
                "Spline-stage diagnostic: initial_xy=%.5f rebound_xy=%.5f final_xy=%.5f "
                "start=[%.4f %.4f %.4f] target=[%.4f %.4f %.4f]",
                diagnostic_initial_length, diagnostic_rebound_length,
                diagnosticHorizontalLength(pos), start_pt.x(), start_pt.y(), start_pt.z(),
                local_target_pt.x(), local_target_pt.y(), local_target_pt.z());
  }

  recordDetourSnapshot(pos, ts, start_pt, local_target_pt, start_yaw,
                             start_end_derivatives);

  // save planned results
  updateTrajInfo(pos, node_->now());
  local_data_.collision_free_prefix_ = collision_free_prefix;
  grid_map_->rememberAcceptedCollisionMap();

  cout << "total time:\033[32m" << (t_init + t_opt + t_refine)
       << "\033[0m,optimize:" << (t_init + t_opt) << ",refine:" << t_refine << endl;

  // success. YoY
  continuous_failures_count_ = 0;
  return true;
}

bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos) {
  Eigen::MatrixXd control_points(3, 6);
  for (int i = 0; i < 6; i++) {
    control_points.col(i) = stop_pos;
  }

  updateTrajInfo(nav_trajectory::UniformBspline(control_points, 3, 1.0), node_->now());

  return true;
}

bool SCANPlannerManager::refineTrajAlgo(nav_trajectory::UniformBspline &traj,
                                        vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                        double &ts, Eigen::MatrixXd &optimal_control_points) {
  double t_inc;

  Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

  // std::cout << "ratio: " << ratio << std::endl;
  reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

  traj = nav_trajectory::UniformBspline(ctrl_pts, 3, ts);

  double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
  bspline_optimizer_rebound_->ref_pts_.clear();
  for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
    bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

  bool success =
      bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);
  recordSplineStage(success ? "refine_ok" : "refine_failed", optimal_control_points, ts);

  return success;
}

void SCANPlannerManager::updateTrajInfo(const nav_trajectory::UniformBspline &position_traj,
                                        const rclcpp::Time time_now) {
  local_data_.collision_free_prefix_ = false;
  local_data_.start_time_ = time_now;
  local_data_.position_traj_ = position_traj;
  local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
  local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
  local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
  local_data_.duration_ = local_data_.position_traj_.getTimeSum();
  local_data_.traj_id_ += 1;
}

bool SCANPlannerManager::checkDynamicFeasibility(nav_trajectory::UniformBspline position_traj) {
  const double peak_speed = maximumPlanarSplineSpeed(position_traj);
  const double vel_limit = pp_.max_vel_ * (1.0 + 1e-6);
  if (!std::isfinite(peak_speed) || peak_speed > vel_limit) {
    RCLCPP_WARN(node_->get_logger(),
                "Trajectory horizontal speed %.6f exceeds execution limit %.6f; skip this plan",
                peak_speed, pp_.max_vel_);
    return false;
  }
  const double peak_acceleration = maximumPlanarSplineAcceleration(position_traj);
  if (!std::isfinite(peak_acceleration) ||
      peak_acceleration > pp_.max_acc_ * (1.0 + 1e-6)) {
    RCLCPP_WARN(node_->get_logger(),
                "Trajectory horizontal acceleration %.6f exceeds execution limit %.6f; skip this plan",
                peak_acceleration, pp_.max_acc_);
    return false;
  }

  return true;
}

void SCANPlannerManager::reparamBspline(nav_trajectory::UniformBspline &bspline,
                                        vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                        Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc) {
  double time_origin = bspline.getTimeSum();
  int seg_num = bspline.getControlPoint().cols() - 3;
  // double length = bspline.getLength(0.1);
  // int seg_num = ceil(length / pp_.ctrl_pt_dist);

  bspline.lengthenTime(ratio);
  double duration = bspline.getTimeSum();
  dt = duration / double(seg_num);
  time_inc = duration - time_origin;

  vector<Eigen::Vector3d> point_set;
  for (double time = 0.0; time <= duration + 1e-4; time += dt) {
    point_set.push_back(bspline.evaluateDeBoorT(time));
  }
  nav_trajectory::UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative,
                                                        ctrl_pts);
  recordSplineStage("retimed_parameterized", ctrl_pts, dt);
  enforceCubicStartState(ctrl_pts, dt, point_set.front(),
                         start_end_derivative[0], start_end_derivative[2]);
  recordSplineStage("retimed_initial", ctrl_pts, dt);
}

} // namespace scan_planner
