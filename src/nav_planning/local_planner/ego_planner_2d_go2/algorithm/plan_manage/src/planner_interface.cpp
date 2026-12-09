#include "planner_interface.h"

namespace ego_planner
{

    PlannerInterface::PlannerInterface()
    {

    }

    PlannerInterface::~PlannerInterface()
    {

    }

    void PlannerInterface::initParam(double max_vel,double max_acc,double max_jerk)
    {
        pp_.max_vel_ = max_vel;
        pp_.max_acc_ = max_acc;
        pp_.max_jerk_ = max_jerk;
        pp_.feasibility_tolerance_ = 0.05;
        pp_.ctrl_pt_dist = 0.4;
        pp_.planning_horizen_ = 5.0;
    }
    
    void PlannerInterface::initEsdfMap(double x_size,double y_size,double z_size,double resolution, Eigen::Vector3d origin,double inflate_values)
    {
        std::cout << "x_size =" << x_size << " y_size =" << y_size << " z_size" << z_size << std::endl;
        std::cout << "resolution =" << resolution << std::endl;
        std::cout << "origin =" << origin << std::endl;
        std::cout << "inflate_values =" << inflate_values << std::endl;
        //初始化gridmap地图
        Eigen::Vector2i map_size(x_size,y_size);     
        grid_map_     = std::make_shared<GridMap2D>(resolution,map_size);
        grid_map_->setInflateRadius(inflate_values);

        bspline_optimizer_rebound_.reset(new BsplineOptimizer);
        bspline_optimizer_rebound_->setParam(pp_.max_vel_, pp_.max_acc_);
        bspline_optimizer_rebound_->setEnvironment(grid_map_);
        bspline_optimizer_rebound_->a_star_.reset(new AStar);
        bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector2i(100, 100));
       
    }


    
    void PlannerInterface::setObstacles(std::vector<ObstacleInfo> &obstacle)
    {
        for(int i = 0; i < obstacle.size();i++)
        {
            Eigen::Vector2d coord(obstacle[i].x,obstacle[i].y);
            Eigen::Vector2i res;
            res = grid_map_->worldToGrid(coord);
            grid_map_->setObstacle(res, true);
        }

        grid_map_->inflate();

        // for(int i = 0; i < obstacle.size();i++)
        // {
        //     Eigen::Vector3d pos;
        //     pos[0] = obstacle[i].x;
        //     pos[1] = obstacle[i].y;
        //     pos[2] = 1;
        //     grid_map_->getInflateOccupancy(pos);
        //     std::cout << "grid_map_->getInflateOccupancy(pos); =pos " << pos << " ," << grid_map_->getInflateOccupancy(pos) << std::endl;
        // }
       

    }

    void PlannerInterface::setCurrentVehiclePos(PathPoint& cur_pose)
    {
        cur_pose_ = cur_pose;
        // grid_map_->resetGrids();
    }  

    void PlannerInterface::setGridMap(PathPoint& cur_pose)
    {
        grid_map_->setCurPose(cur_pose.x,cur_pose.y); // only once
    }

    void PlannerInterface::getObstacles(std::vector<ObstacleInfo> &obstacle)
    {
        std::vector<Eigen::Vector2d> inflated_cloud = grid_map_->getObstaclePointCloud();

        for (const auto& point : inflated_cloud)
        {
            ObstacleInfo temp;
            temp.x = static_cast<float>(point.x()); // 解析 x
            temp.y = static_cast<float>(point.y()); // 解析 y
            obstacle.push_back(temp);
        }



        //         // 1. 获取膨胀后的障碍物点云（默认）
        // std::vector<Eigen::Vector2d> inflated_cloud = grid_map.getObstaclePointCloud();

        // // 2. 获取原始障碍物点云
        // std::vector<Eigen::Vector2d> raw_cloud = grid_map.getObstaclePointCloud(false);
    }





    
    void PlannerInterface::getAStarPath(vector<vector<Eigen::Vector2d>>& a_star_path)
    {
        a_star_path = a_star_pathes_;

    }


    bool PlannerInterface::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel,vector<Eigen::Vector3d> point_set)
    {
        vector<Eigen::Vector3d> start_end_derivatives;
        double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
        start_end_derivatives.push_back(start_vel);
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(start_acc);
        start_end_derivatives.push_back(start_acc);

        Eigen::MatrixXd ctrl_pts_3d;
        UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts_3d);
         
        Eigen::MatrixXd ctrl_pts_2d;

        ctrl_pts_2d = ctrl_pts_3d.topRows(2);

        a_star_pathes_ = bspline_optimizer_rebound_->initControlPoints(ctrl_pts_2d, true);
        
        static int vis_id = 0;
        
        /*** STEP 2: OPTIMIZE ***/
        bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts_2d, ts);
        cout << "first_optimize_step_success flag=" << flag_step_1_success << endl;
        if (!flag_step_1_success)
        {
            std::cout << "轨迹优化器优化失败！"  << std::endl;
            continous_failures_count_++;
            return false;
        }
        else 
        {
            std::cout << "轨迹优化器优化成功！"  << std::endl;
        }

        // Initialize rebound from the upstream least-squares spline. Enforce
        // measured p/v/a on the execution spline after solving; the adapter
        // checks this geometry on the current grid before publication.
        const Eigen::Vector2d start_position = start_pt.head<2>();
        const Eigen::Vector2d velocity_step = start_vel.head<2>() * ts;
        const Eigen::Vector2d acceleration_step = start_acc.head<2>() * ts * ts;
        ctrl_pts_2d.col(0) = start_position - velocity_step + acceleration_step / 3.0;
        ctrl_pts_2d.col(1) = start_position - acceleration_step / 6.0;
        ctrl_pts_2d.col(2) = start_position + velocity_step + acceleration_step / 3.0;


        ctrl_pts_3d = bspline_optimizer_rebound_->convert2DTo3D(ctrl_pts_2d);
        /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
        UniformBspline pos = UniformBspline(ctrl_pts_3d, 3, ts);
        pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

        double ratio;
        bool flag_step_2_success = true;
        if (false)  // Upstream develop disables the separate refinement stage.
        {
            cout << "Need to reallocate time." << endl;

            Eigen::MatrixXd optimal_control_points;
            flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
            if (flag_step_2_success)
                pos = UniformBspline(optimal_control_points, 3, ts);
        }

        if (!flag_step_2_success)
        {
            printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
            continous_failures_count_++;
            // return false;
        }
    
        updateTrajInfo(pos);

        continous_failures_count_ = 0;

        return true;
    }

    bool PlannerInterface::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
    {

        Eigen::MatrixXd optimal_control_point_temp;
        double t_inc;

        Eigen::MatrixXd ctrl_pts; 

        reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

        Eigen::MatrixXd ctrl_pts_2d;

        ctrl_pts_2d = ctrl_pts.topRows(2);

        traj = UniformBspline(ctrl_pts, 3, ts);

        

        double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);

        bspline_optimizer_rebound_->ref_pts_.clear();

        for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
            bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t).topRows(2));

        bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts_2d, ts, optimal_control_point_temp);

        optimal_control_points = bspline_optimizer_rebound_->convert2DTo3D(optimal_control_point_temp);
         
        return success;
    }

    void PlannerInterface::updateTrajInfo(const UniformBspline &position_traj)
    {
        local_data_.position_traj_ = position_traj;
        local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
        local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
        local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
        local_data_.duration_ = local_data_.position_traj_.getTimeSum();
        local_data_.traj_id_ += 1;
    }

    void PlannerInterface::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                            Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
    {
        double time_origin = bspline.getTimeSum();
        int seg_num = bspline.getControlPoint().cols() - 3;

        bspline.lengthenTime(ratio);
        double duration = bspline.getTimeSum();
        dt = duration / double(seg_num);
        time_inc = duration - time_origin;

        vector<Eigen::Vector3d> point_set;
        for (double time = 0.0; time <= duration + 1e-4; time += dt)
        {
            point_set.push_back(bspline.evaluateDeBoorT(time));
        }

        UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
    }


}
