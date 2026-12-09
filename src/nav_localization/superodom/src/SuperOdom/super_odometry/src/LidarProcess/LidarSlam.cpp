
// LOCAL
#include "super_odometry/LidarProcess/LidarSlam.h"

//TODO: add to header file
double pose_parameters[7] = {0, 0, 0, 0, 0, 0, 1};
Eigen::Map<Eigen::Vector3d> T_w_curr(pose_parameters);
Eigen::Map<Eigen::Quaterniond> Q_w_curr(pose_parameters + 3);

// A relative gyro tilt measurement constrains roll/pitch, never height or yaw.
// Jacobian uses the same right-local quaternion update as PoseLocalParameterization.
class GyroTiltPrior final : public ceres::SizedCostFunction<3, 7> {
    Eigen::Vector3d reference_;
    double weight_;
public:
    GyroTiltPrior(const Eigen::Quaterniond &q, double weight)
        : reference_(q.conjugate()*Eigen::Vector3d::UnitZ()), weight_(weight) {}
    bool Evaluate(double const *const *p, double *r, double **j) const override {
        const Eigen::Map<const Eigen::Quaterniond> q(p[0]+3);
        const Eigen::Vector3d g=q.conjugate()*Eigen::Vector3d::UnitZ();
        Eigen::Map<Eigen::Vector3d> residual(r);
        residual=weight_*(g-reference_);
        if (j && j[0]) {
            Eigen::Map<Eigen::Matrix<double,3,7,Eigen::RowMajor>> jac(j[0]);
            jac.setZero();
            Eigen::Matrix3d cross;
            cross << 0,-g.z(),g.y(),g.z(),0,-g.x(),-g.y(),g.x(),0;
            jac.block<3,3>(0,3)=weight_*cross;
        }
        return true;
    }
};

namespace super_odometry {


    LidarSLAM::LidarSLAM() {
        EdgesPoints.reset(new PointCloud());
        PlanarsPoints.reset(new PointCloud());
        WorldEdgesPoints.reset(new PointCloud());
        WorldPlanarsPoints.reset(new PointCloud());
        pcl_to_save.reset(new pcl::PointCloud<pcl::PointXYZI>());
    }
    void LidarSLAM::initROSInterface(rclcpp::Node::SharedPtr node) {
        node_ = node;
        pubUncertaintyX=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_X", 1);
        pubUncertaintyY=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_Y", 1);
        pubUncertaintyZ=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_Z", 1);
        pubUncertaintyRoll=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_roll", 1);
        pubUncertaintyPitch=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_pitch", 1);
        pubUncertaintyYaw=node_->create_publisher<std_msgs::msg::Float32>(ProjectName+"uncertainty_yaw", 1);
    }

    void LidarSLAM::Localization(
        bool initialization,
        PredictionSource predictodom,
        Transformd position,
        pcl::PointCloud<Point>::Ptr edge_point,
        pcl::PointCloud<Point>::Ptr planner_point,
        double timeLaserOdometry){  
       
       //Initialize state with current position 
       initializeState(initialization, position);

       //ProcessInputClouds (we remove the edge points in optimization step)
       processInputClouds(edge_point, planner_point);

       //Intialize and perform localization and mapping
       if(!initialization){
        initializeMapping(timeLaserOdometry);
       } else{
        EstimateLidarUncertainty();
        performLocalizationAndMapping(predictodom, timeLaserOdometry); 
       }
    }
     
    void LidarSLAM::initializeState(bool initialization, const Transformd&position){
        T_w_lidar=position;
        T_w_initial_guess=position;
        last_T_w_lidar=T_w_lidar;
    }
    

    void LidarSLAM::transformAndAddToMap(const pcl::PointCloud<Point>::Ptr&source_cloud, 
        pcl::PointCloud<Point>::Ptr&world_cloud, bool is_edge){

         //prepare point cloud 
         world_cloud->clear();
         world_cloud->points.reserve(source_cloud->size());
         world_cloud->header=source_cloud->header;

         //Transform points to world frame 
         for (const Point&p: *source_cloud){
            world_cloud->push_back(utils::TransformPointd(p,T_w_lidar));
         }

         //Add to local map 
         if(is_edge){
            localMap.addEdgePointCloud(*world_cloud);
         }else{
            localMap.addSurfPointCloud(*world_cloud);
         }

         // Save world cloud to .ply file
         if (SAVE_PLY) {
            *pcl_to_save += *world_cloud;
            utils::savePly(pcl_to_save, node_);
         }

    }
    

    void LidarSLAM::initializeMapping(double timeLaserOdometry){
        //clear map and reset statistics 
        
        //set origin for local map 
        localMap.setOrigin(T_w_lidar.pos);

        //Transform and add feature points to map 
        transformAndAddToMap(EdgesPoints, WorldEdgesPoints, true);
        transformAndAddToMap(PlanarsPoints, WorldPlanarsPoints, false);

        lasttimeLaserOdometry=timeLaserOdometry;
    }
    

    void LidarSLAM::processInputClouds(const pcl::PointCloud<Point>::Ptr&edge_point, const pcl::PointCloud<Point>::Ptr&planner_point){
        //clear and reserve space for efficiency 
        EdgesPoints->clear();
        PlanarsPoints->clear();
        EdgesPoints->reserve(edge_point->size());
        PlanarsPoints->reserve(planner_point->size());
        *EdgesPoints=*edge_point;
        *PlanarsPoints=*planner_point;
    }    
    
     void LidarSLAM::performLocalizationAndMapping(PredictionSource predictodom, double timeLaserOdometry)
    {  
        //intialize optimization state 
        prepareOptimizationState();

        //Check if we have enough features for optimization 
        if(!hasEnoughFeatures()){
            RCLCPP_WARN(node_->get_logger(), "Not enough features for optimization");
            return;
        }
        //Perform ICP iteration 
        TicToc t_opt;
        for (size_t icp_iter=0; icp_iter<LocalizationICPMaxIter; ++icp_iter){
        //Extract features 
        int edge_num=0; int planner_num=0;
        ResetDistanceParameters();
        super_odometry_msgs::msg::IterationStats iter_stats;

        tbb::concurrent_vector<OptimizationParameter> feature_corres;
        extractFeaturesConstraints(feature_corres, edge_num, planner_num);
        
        //Setup and solve the optimization problem 
        Transformd previous_T(T_w_lidar);
      
        auto problem=setupOptimizationProblem(feature_corres, predictodom, T_w_initial_guess);
        auto summary=solveOptimizationProblem(problem);
        
        //Update pose estimates 
        T_w_lidar.pos=T_w_curr;
        T_w_lidar.rot=Q_w_curr;
        //Record iteration statistics 
        recordIterationStats(iter_stats, planner_num, edge_num, previous_T, T_w_lidar);
        //Check for convergence 
        
        // ========== 计算ICP对齐的不确定性估计 ==========
        // 当优化成功收敛或达到最大迭代次数时，估计本次配准的误差和不确定性
        if ((summary.num_successful_steps == 1) ||(icp_iter == this->LocalizationICPMaxIter - 1)) {
            // 计算LocalizationUncertainty，包含：
            // 1. 6x6协方差矩阵 Covariance
            // 2. 位置误差 PositionError 和方向 PositionErrorDirection
            // 3. 姿态误差 OrientationError 和方向 OrientationErrorDirection  
            // 4. 位置和姿态的逆条件数 PosInverseConditionNum, OriInverseConditionNum
            this->LocalizationUncertainty =
                    EstimateRegistrationError(problem, 100);
            
            // 注意：LocalizationUncertainty主要用于以下目的：
            // 1. 调试和分析：了解每帧位姿估计的可靠性
            // 2. 未来扩展：可用于构建位姿图的信息矩阵（协方差的逆）
            // 3. 质量监控：通过逆条件数判断是否发生退化
            // 
            // 当前版本中，LocalizationUncertainty主要作为调试信息存储，
            // 实际的退化检测和权重调整主要依靠 EstimateLidarUncertainty()
            // 和 lidarOdomUncer (基于特征可观测性直方图的方法)
            
            break;
        
        }

      }
      
      //post-optimization processing 
      performPostOptimizationProcessing(timeLaserOdometry, t_opt, stats);
    }

    
    void LidarSLAM::performPostOptimizationProcessing(double timeLaserOdometry, TicToc &t_opt, super_odometry_msgs::msg::OptimizationStats &stats) {
        // Apply manual yaw correction
        MannualYawCorrection();
        
        // Update statistics
        updateOptimizationStats(t_opt, stats);
        
        // Check motion thresholds and update map
        if (checkMotionThresholds(timeLaserOdometry, stats)) {
            // Transform and add new features to map
            transformAndAddToMap(EdgesPoints, WorldEdgesPoints, true);
            transformAndAddToMap(PlanarsPoints, WorldPlanarsPoints, false);
        }
        
        // Update timing
        lasttimeLaserOdometry = timeLaserOdometry;
    }

    bool LidarSLAM::checkMotionThresholds(double timeLaserOdometry, super_odometry_msgs::msg::OptimizationStats &stats) {
    
        bool acceptResult = true;
        double delta_t = timeLaserOdometry - lasttimeLaserOdometry;
        
        // Check velocity threshold
        if (stats.translation_from_last/delta_t > OptSet.velocity_failure_threshold) {
            T_w_lidar = last_T_w_lidar;
            startupCount = 5;
            acceptResult = false;
            RCLCPP_WARN(node_->get_logger(), "large motion detected, ignoring predictor for a while");
        }
        
        // Check small motion threshold
        if (stats.translation_from_last < 0.02 && stats.rotation_from_last < 0.005) {
            acceptResult = false;
            T_w_lidar = last_T_w_lidar;
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                                "very small motion, not accumulating. %f", stats.translation_from_last);
        }
    acceptResult = true;
    return acceptResult;
}


    void LidarSLAM::updateOptimizationStats(TicToc &t_opt, super_odometry_msgs::msg::OptimizationStats &stats){
        double time_duration = t_opt.toc();
        stats.time_elapsed = time_duration;
        Transformd total_incremental_T;
        total_incremental_T = T_w_initial_guess.inverse() * T_w_lidar;
        stats.total_translation = (total_incremental_T).pos.norm();
        stats.total_rotation = 2 * atan2(total_incremental_T.rot.vec().norm(), total_incremental_T.rot.w());
        Transformd diff_from_last_T = last_T_w_lidar.inverse() * T_w_lidar;

        stats.translation_from_last = diff_from_last_T.pos.norm();
        stats.rotation_from_last = 2 * atan2(diff_from_last_T.rot.vec().norm(), diff_from_last_T.rot.w());
        last_T_w_lidar=T_w_lidar;
    }


    ceres::Problem LidarSLAM::setupOptimizationProblem(const tbb::concurrent_vector<OptimizationParameter>&features_corres, 
                                                       PredictionSource predictsource, const Transformd&position){
        ceres::Problem::Options problem_options; 
        ceres::Problem problem(problem_options);
        problem.AddParameterBlock(pose_parameters, 7, new PoseLocalParameterization());

        //Add feature constraints
        addFeatureConstraints(problem, features_corres);
        if (OptSet.tilt_prior_weight > 0.0)
            problem.AddResidualBlock(new GyroTiltPrior(OptSet.tilt_prior_reference,
                OptSet.tilt_prior_weight), nullptr, pose_parameters);

       
        //Add absolute pose constraints if needed 
        if(shouldAddAbsolutePoseConstraints(predictsource)){
            addAbsolutePoseConstraints(problem,position, features_corres.size());
        }
        return problem;
    }

    ceres::Solver::Summary LidarSLAM::solveOptimizationProblem(ceres::Problem&problem){
        ceres::Solver::Options options;
        options.max_num_iterations=4;
        options.linear_solver_type=ceres::DENSE_QR;
        options.minimizer_progress_to_stdout=false;
        options.check_gradients=false;
        options.gradient_check_relative_precision=1e-4;
        ceres::Solver::Summary summary; 
        ceres::Solve(options, &problem, &summary);
        return summary;
    }

    void LidarSLAM::recordIterationStats(super_odometry_msgs::msg::IterationStats& iter_stats,
                                        int surf_num, int edge_num, Transformd&previous_T, Transformd&current_T){
        //Record iteration statistics 
        iter_stats.num_surf_from_scan=surf_num;
        iter_stats.num_corner_from_scan=edge_num;
        Transformd incremental_T=previous_T.inverse()*current_T;
        iter_stats.translation_norm=incremental_T.pos.norm();
        iter_stats.rotation_norm=2*atan2(incremental_T.rot.vec().norm(), incremental_T.rot.w());
        stats.iterations.push_back(iter_stats);
    }
    

    void LidarSLAM::addFeatureConstraints(ceres::Problem&problem, const tbb::concurrent_vector<OptimizationParameter>&features_corres){
        //Add edge constraints 
       int edge_num=0;
       int planner_num=0;
        for(const auto&constraint: features_corres){
            if(constraint.feature_type==FeatureType::EdgeFeature){
            ceres::CostFunction*cost_function=new EdgeAnalyticCostFunction
            (constraint.Xvalue, constraint.corres.first, constraint.corres.second);
            // Use a robustifier to limit the outlier contribution 
            auto *loss_function=new ceres::TukeyLoss(std::sqrt(3*localMap.lineRes_));
            // Weight the contribution of the given match by its reliability 
            auto *weight_function=new ceres::ScaledLoss(loss_function, constraint.residualCoefficient, ceres::TAKE_OWNERSHIP);
            problem.AddResidualBlock(cost_function, weight_function, pose_parameters);
            edge_num++;
            }else if(constraint.feature_type==FeatureType::PlaneFeature){
                ceres::CostFunction*cost_function=new SurfNormAnalyticCostFunction(constraint.Xvalue, constraint.NormDir, constraint.negative_OA_dot_norm);
                // Use a robustifier to limit the outlier contribution 
                auto *loss_function=new ceres::TukeyLoss(std::sqrt(3*localMap.planeRes_));
                // Weight the contribution of the given match by its reliability 
                auto *weight_function=new ceres::ScaledLoss(loss_function, constraint.residualCoefficient, ceres::TAKE_OWNERSHIP);
                problem.AddResidualBlock(cost_function, weight_function, pose_parameters);
                planner_num++;
            }
        }
        stats.prediction_source=0;
    }
    
    bool LidarSLAM::shouldAddAbsolutePoseConstraints(PredictionSource predictodom){
        return predictodom==PredictionSource::VIO_ODOM and isDegenerate==true and Visual_confidence_factor!=0;
    }

    void LidarSLAM::addAbsolutePoseConstraints(ceres::Problem&problem, const Transformd&position, int good_feature_num){
        //Add absolute pose constraint 
        // 根据LiDAR不确定性调整信息矩阵（协方差的逆）
       Eigen::Matrix<double, 6, 6, Eigen::RowMajor> information;
       information.setIdentity();

        // uncertainty_x越大（可观性越好），信息矩阵权重越高
       information(0, 0) =(1 - lidarOdomUncer.uncertainty_x) * std::max(50, int(good_feature_num*0.1))* Visual_confidence_factor;
       information(1, 1) =(1 - lidarOdomUncer.uncertainty_y) * std::max(50, int(good_feature_num*0.1))* Visual_confidence_factor;
       information(2, 2) =(1 - lidarOdomUncer.uncertainty_z) * std::max(50, int(good_feature_num*0.1))* Visual_confidence_factor;
       information(3, 3) = std::max(10, int(good_feature_num*0.01)) * Visual_confidence_factor;
       information(4, 4) = std::max(10, int(good_feature_num*0.01)) * Visual_confidence_factor;
       information(5, 5) = std::max(5, int(good_feature_num*0.001)) * 0;     
       
       // 添加到优化问题
       SE3AbsolutatePoseFactor *absolutatePoseFactor=new SE3AbsolutatePoseFactor(position, information);
       problem.AddResidualBlock(absolutatePoseFactor, nullptr, pose_parameters);
       stats.prediction_source=1;
    }
    void LidarSLAM::extractFeaturesConstraints(
        tbb::concurrent_vector<LidarSLAM::OptimizationParameter>&feature_corres,
        int &edge_num, int &planner_num){

        //Process edge features 
        processEdgeFeatures(feature_corres, edge_num);

        //Process planner features 
        processPlannerFeatures(feature_corres,planner_num);
    }

    void LidarSLAM::processEdgeFeatures(tbb::concurrent_vector<OptimizationParameter>&features_corres, int &edge_num){
        if(EdgesPoints->empty()) return; 
        edge_num=0;
        for(const auto&p: *EdgesPoints){
            auto constraint=ComputeLineDistanceParameters(localMap, p);
            if(constraint.match_result==MatchingResult::SUCCESS){
                features_corres.push_back(constraint);
                edge_num++;
            }
        MatchRejectionHistogramLine[constraint.match_result]++;
        }
    }

    void LidarSLAM::processPlannerFeatures(tbb::concurrent_vector<OptimizationParameter>&features_corres, int &planner_num){
        if(PlanarsPoints->empty()) return;
        
        double sampling_rate=calculateSamplingRate(PlanarsPoints->size());
        planner_num=0;
        for(size_t i=0; i<PlanarsPoints->size(); ++i){
            if(!shouldProcessPoint(i,sampling_rate)) continue;
            const Point&p=PlanarsPoints->points[i];
            auto constraint=ComputePlaneDistanceParameters(localMap, p);
            if(constraint.match_result==MatchingResult::SUCCESS){
                features_corres.push_back(constraint);
                planner_num++;
                //update observability histogram
                const auto&obs=constraint.feature.observability;
                PlaneFeatureHistogramObs[obs[0]]++;
                PlaneFeatureHistogramObs[obs[1]]++;
                PlaneFeatureHistogramObs[obs[2]]++;
            }
            MatchRejectionHistogramPlane[constraint.match_result]++;
        }
       
    } 

    double LidarSLAM::calculateSamplingRate(size_t num_points){
        if(num_points>OptSet.max_surface_features){   
            return 1.0*OptSet.max_surface_features/num_points;
        }
        return -1.0;
    }

    bool LidarSLAM::shouldProcessPoint(size_t index, double sampling_rate){
        if(sampling_rate<0.0) return true;
        double remainder = fmod(index*sampling_rate, 1.0);
        if (remainder + 0.001 > sampling_rate)
            return false;
        return true;
    }

    void LidarSLAM::prepareOptimizationState(){
        
        pos_in_localmap=localMap.shiftMap(T_w_lidar.pos); 
        T_w_curr=T_w_lidar.pos;
        Q_w_curr=T_w_lidar.rot; 

        auto [edge_count, planner_count]=localMap.get5x5LocalMapFeatureSize(pos_in_localmap);
        updateFeatureStats(edge_count, planner_count);
    } 

    void LidarSLAM::updateFeatureStats(size_t edge_count, size_t planner_count){
        stats.laser_cloud_corner_from_map_num = edge_count;
        stats.laser_cloud_surf_from_map_num = planner_count;
        stats.laser_cloud_corner_stack_num = EdgesPoints->size();
        stats.laser_cloud_surf_stack_num = PlanarsPoints->size();
        stats.iterations.clear();
    }
    
    bool LidarSLAM::hasEnoughFeatures(){
         return stats.laser_cloud_surf_from_map_num>50;
    }
    void LidarSLAM::ComputePointInitAndFinalPose(
            LidarSLAM::MatchingMode matchingMode, const LidarSLAM::Point &p,
            Eigen::Vector3d &pInit, Eigen::Vector3d &pFinal) {
      
        const bool is_local_lization_step =
                matchingMode == MatchingMode::LOCALIZATION;
        const Eigen::Vector3d pos = p.getVector3fMap().cast<double>();

        if (this->Undistortion == UndistortionMode::OPTIMIZED and
            is_local_lization_step) {

        } else if (this->Undistortion == UndistortionMode::APPROXIMATED and
                   is_local_lization_step) {

        } else {
            pInit = pos;
            pFinal = this->T_w_lidar * pos;
        }
    }

LidarSLAM::OptimizationParameter LidarSLAM::ComputeLineDistanceParameters(
            LocalMap &local_map, const LidarSLAM::Point &p) {
    // 1. Initialize point
    Eigen::Vector3d pInit, pFinal;
    OptimizationParameter result;
    Eigen::Vector3d mean;
    Eigen::Vector3d eigenvalues;
    Eigen::Matrix3d eigenvectors;
    if (!initializeAndTransformPoint(p, pInit, pFinal)) {
        result.match_result = MatchingResult::INVAVLID_NUMERICAL;
        return result;
    }

    // 2. Find neighbors using line-specific search
    std::vector<Point> nearest_pts;
    std::vector<float> nearest_dist;
    Point query{pFinal.x(), pFinal.y(), pFinal.z()};
    bool found = local_map.nearestKSearchSpecificEdgePoint(
                query, nearest_pts, nearest_dist, LocalizationLineDistanceNbrNeighbors,
                static_cast<float>(this->LocalizationLineMaxDistInlier));
 
    if (!validateNeighborSearch(found, nearest_pts, nearest_dist, result)) {
        return result;
    }

    // 3. Compute and validate PCA
    if (!computePCAForFeature(nearest_pts, mean, eigenvalues, eigenvectors, result, FeatureType::EdgeFeature)) {
        return result;
    }

    // 4. Process results using shared components
    result=processLineResults(pInit, mean, eigenvalues, eigenvectors, nearest_pts, 3*local_map.lineRes_);
    return result;
}


LidarSLAM::OptimizationParameter LidarSLAM::processLineResults(
                                  const Eigen::Vector3d &pInit,
                                  const Eigen::Vector3d &mean,
                                  const Eigen::Vector3d &eigenvalues,
                                  const Eigen::Matrix3d &eigenvectors,
                                  const std::vector<Point> &nearest_pts,
                                  double square_max_dist) {
    OptimizationParameter result;
  // 1. Get line direction (principal component)
    Eigen::Vector3d line_direction = eigenvectors.col(2);
    line_direction.normalize();

    // 2. Compute projection matrix for point-to-line distance
    Eigen::Matrix3d projection_matrix = Eigen::Matrix3d::Identity() - 
    line_direction * line_direction.transpose();
    
    // 3. Validate projection matrix
    if (!projection_matrix.allFinite()) {
        result.match_result = MatchingResult::INVAVLID_NUMERICAL;
        return result;
    }

    // 4. Compute quality metrics
    double meanSquareDist = 0.0;
    for (const auto &pt : nearest_pts) {
        Eigen::Vector3d point_vec(pt.x, pt.y, pt.z);
        double squareDist = (point_vec - mean).transpose() * 
                           projection_matrix * (point_vec - mean);

        if (squareDist > 3*localMap.lineRes_) {
            result.match_result = MatchingResult::MSE_TOO_LARGE;
            return result;
        }
        meanSquareDist += squareDist;
    }
    meanSquareDist /= static_cast<double>(nearest_pts.size());

    // 5. Compute quality coefficient
    double fitQualityCoeff = 1.0 - std::sqrt(meanSquareDist / (3*localMap.lineRes_));

    // 6. Compute line endpoints for correspondence
    const double line_segment_length = 0.1; // 10cm line segment
    Eigen::Vector3d point_a = line_segment_length * line_direction + mean;
    Eigen::Vector3d point_b = -line_segment_length * line_direction + mean;

    // 7. Set result parameters
    result.feature_type = FeatureType::EdgeFeature;
    result.match_result = MatchingResult::SUCCESS;
    result.Avalue = projection_matrix;
    result.Pvalue = mean;
    result.Xvalue = pInit;
    result.corres = std::make_pair(point_a, point_b);
    result.TimeValue = 1.0;  // TODO: should be point cloud time
    result.residualCoefficient = fitQualityCoeff;
    return result;
}   

bool LidarSLAM::validateNeighborSearch(
        bool found,
        const std::vector<Point> &nearest_pts,
        const std::vector<float> &nearest_dist,
        OptimizationParameter &result) {
    
    if (!found || nearest_pts.size() < LocalizationMinmumLineNeighborRejection) {
        result.match_result = MatchingResult::NOT_ENOUGH_NEIGHBORS;
        return false;
    }

    if (nearest_dist.back() > 3*localMap.lineRes_) {
        result.match_result = MatchingResult::NEIGHBORS_TOO_FAR;
        return false;
    }

    return true;
}

LidarSLAM::OptimizationParameter LidarSLAM::ComputePlaneDistanceParameters(
            LocalMap &local_map, const Point &p) {
        OptimizationParameter result;
    // 1. Initialize and transform point
  
    Eigen::Vector3d pInit, pFinal;
    if (!initializeAndTransformPoint(p, pInit, pFinal)) {
        result.match_result = MatchingResult::INVAVLID_NUMERICAL;
        return result;
    }
    // 2. Set search parameters
    const size_t requiredNearest = LocalizationPlaneDistanceNbrNeighbors;
    const double square_max_dist = 3 * local_map.planeRes_;

    // 3. Find nearest neighbors
    std::vector<Point> nearest_pts;
    std::vector<float> nearest_dist;
    if (!findNearestNeighbors(local_map, pFinal, nearest_pts, nearest_dist, 
                             requiredNearest, 5, square_max_dist, result)) {
        return result;
    }

    // 4. Perform PCA analysis
    Eigen::Vector3d mean;
    Eigen::Vector3d eigenvalues;
    Eigen::Matrix3d eigenvectors;
    Eigen::Vector3d plane_normal;
    double negative_OA_dot_norm;
    if (!computePCAForFeature(nearest_pts, mean, eigenvalues, eigenvectors, result, FeatureType::PlaneFeature)) {
        return result;
    }

    // Centered PCA already supplies a unit plane normal. Unlike A*n=-1,
    // this fit is invariant to map-origin translation and permits d=0.
    plane_normal = eigenvectors.col(0);
    negative_OA_dot_norm = -plane_normal.dot(mean);
    // 5. Validate and compute quality metrics
    double meanSquareDist = computePlaneQualityMetrics(nearest_pts, plane_normal, 
                                                      negative_OA_dot_norm, result);
    if (result.match_result != MatchingResult::SUCCESS) {
        return result;
    }
    
    // 6. Check normal direction
    Eigen::Vector3d correct_normal;
    Eigen::Vector3d curr_point(pFinal.x(), pFinal.y(), pFinal.z());
    Eigen::Vector3d viewpoint_direction = curr_point;
    Eigen::Vector3d normal=eigenvectors.col(0);
    double dot_product = viewpoint_direction.dot(normal);
    correct_normal=normal;
    if (dot_product < 0)
        correct_normal = -correct_normal;

    // 7. Compute feature observability
    pcaFeature feature;
    FeatureObservabilityAnalysis(
                feature, pFinal, eigenvalues, correct_normal, eigenvectors.col(2));

    double fitQualityCoeff = 1.0 - sqrt(meanSquareDist / square_max_dist);
    // 8. Set result parameters
    setPlaneResults(result, mean, pInit, plane_normal, negative_OA_dot_norm, feature, fitQualityCoeff);
    return result;
}

/**
 * @brief 特征可观测性分析（Environmental Degeneracy Detection的核心组件）
 * 
 * 这个函数评估每个平面特征对6个自由度（3平移+3旋转）的约束能力。
 * 通过量化每个特征的可观测性，可以识别哪些运动方向缺乏约束（退化）。
 * 
 * @param feature PCA特征结构，用于存储计算结果
 * @param pFinal 特征点在世界坐标系中的位置
 * @param eigenvalues PCA得到的特征值（降序排列）
 * @param normal_direction 平面的法向量
 * @param principal_direction 平面的主方向（最大方差方向）
 * 
 * 理论基础：
 * - 平面约束平移的能力取决于法向量与运动方向的夹角
 * - 平面约束旋转的能力取决于力臂(点位置)与旋转轴的关系
 * - 通过统计各方向的约束特征数，可以检测退化
 */
void LidarSLAM::FeatureObservabilityAnalysis(pcaFeature &feature, const Eigen::Vector3d &pFinal, 
                                          const Eigen::Vector3d &eigenvalues, 
                                          const Eigen::Vector3d &normal_direction, 
                                          const Eigen::Vector3d &principal_direction) {


    // ========== 第一步：初始化特征点和方向向量 ==========
    // 1. Initialize feature point and directions
    feature.pt.x = pFinal.x();
    feature.pt.y = pFinal.y();
    feature.pt.z = pFinal.z();
    
    // 归一化方向向量
    normal_direction.normalized();
    principal_direction.normalized();
    
    // 保存主方向和法向量（用于后续的可观测性计算）
    feature.vectors.principalDirection = principal_direction.cast<float>();
    feature.vectors.normalDirection = normal_direction.cast<float>();
    
    // ========== 第二步：计算特征值和几何属性 ==========
    // 2. Compute eigenvalues and geometric properties
    // 计算线性度、平面度、球形度等几何指标
    computeEigenProperties(feature, eigenvalues);
    
    // ========== 第三步：计算旋转约束能力 ==========
    // 3. Compute rotation axes and cross products
    // 获取当前LiDAR坐标系的旋转轴在世界坐标系中的方向
    auto rotated_axes = computeRotatedAxes();
    // 计算点与法向量的叉乘，评估对各旋转轴的约束能力
    computeCrossProducts(feature, rotated_axes);
    
    // ========== 第四步：计算平移约束能力 ==========
    // 4. Compute translation observability
    // 通过法向量与坐标轴的点乘，评估对各平移方向的约束能力
    computeTranslationObservability(feature, rotated_axes);
    
    // ========== 第五步：综合分析并排序 ==========
    // 5. Analyze feature quality and observability
    // 找出该特征最能约束的几个自由度，用于直方图统计
    analyzeFeatureObservability(feature);
}

/**
 * @brief 计算PCA特征值的几何属性
 * 
 * 通过分析协方差矩阵的特征值，量化局部几何结构的形状特性。
 * 这些属性用于评估特征的质量和可观测性。
 * 
 * @param feature 输出的PCA特征结构
 * @param eigenvalues PCA特征值（已排序：λ1≥λ2≥λ3）
 * 
 * 几何意义：
 * - λ1>>λ2≈λ3: 线性结构（边缘）
 * - λ1≈λ2>>λ3: 平面结构
 * - λ1≈λ2≈λ3: 球形结构（散点）
 */
void LidarSLAM::computeEigenProperties(pcaFeature &feature, const Eigen::Vector3d &eigenvalues) {
    // ========== 第一步：计算特征值的平方根 ==========
    // Compute square roots of eigenvalues
    // 注意：eigenvalues已经是降序排列 eigenvalues(2)≥eigenvalues(1)≥eigenvalues(0)
    // Covariance is positive semidefinite; roundoff can make its zero
    // eigenvalue slightly negative for an exact plane or line.
    feature.values.lamada1 = std::sqrt(std::max(0.0, eigenvalues(2)));
    feature.values.lamada2 = std::sqrt(std::max(0.0, eigenvalues(1)));
    feature.values.lamada3 = std::sqrt(std::max(0.0, eigenvalues(0)));
    
    double sum_lamada = feature.values.lamada1 + feature.values.lamada2 + feature.values.lamada3;
    
    // ========== 第二步：计算曲率 ==========
    // Compute geometric properties
    // 曲率：最小特征值占比，反映局部几何的变化率
    // 曲率越小，结构越平坦/线性
    if (sum_lamada == 0) {
        feature.curvature = 0;
    } else {
        feature.curvature = feature.values.lamada3 / sum_lamada;
    }
    
    // ========== 第三步：计算形状描述符 ==========
    // 这些归一化指标用于分类点云的局部几何形状
    
    // 线性度 (Linearity): 接近1表示线性特征（边缘），接近0表示非线性
    feature.linear_2 = (feature.values.lamada1 - feature.values.lamada2) / feature.values.lamada1;
    
    // 平面度 (Planarity): 接近1表示平面特征，接近0表示非平面
    // 这个值会用于平移可观测性的加权（平面特征对平移约束更强）
    feature.planar_2 = (feature.values.lamada2 - feature.values.lamada3) / feature.values.lamada1;
    
    // 球形度 (Sphericity): 接近1表示散点/球形分布，接近0表示有明确方向性
    feature.spherical_2 = feature.values.lamada3 / feature.values.lamada1;
}


LidarSLAM::RotatedAxes LidarSLAM::computeRotatedAxes() {
    const Eigen::Vector3f x_axis(1, 0, 0);
    const Eigen::Vector3f y_axis(0, 1, 0);
    const Eigen::Vector3f z_axis(0, 0, 1);
    
    Eigen::Quaternionf rot(T_w_lidar.rot.w(), T_w_lidar.rot.x(),
                          T_w_lidar.rot.y(), T_w_lidar.rot.z());
    rot.normalized();
    
    return RotatedAxes{
        rot * x_axis,
        rot * y_axis,
        rot * z_axis
    };
}

/**
 * @brief 计算特征对平移运动的可观测性
 * 
 * 评估该平面特征能多大程度约束X、Y、Z三个方向的平移。
 * 
 * @param feature 特征结构，存储计算结果
 * @param axes 当前LiDAR坐标系的三个轴在世界坐标系中的方向
 * 
 * 理论：
 * - 平面法向量与运动方向平行时，该方向的平移被强约束
 * - 平面法向量与运动方向垂直时，该方向的平移无法被观测
 * - 平面度越高，平面约束越可靠
 * 
 * 示例：
 * - 竖直墙面（法向量水平）能约束水平方向平移，但不能约束Z方向
 * - 地面（法向量竖直）能约束Z方向，但不能约束水平移动
 */
void LidarSLAM::computeTranslationObservability(
        pcaFeature &feature, 
        const RotatedAxes &axes) {
    
    // ========== 平面度加权 ==========
    // 平面度的平方作为置信度权重
    // 只有明确的平面特征（planar_2接近1）才有较高的约束能力
    float planar_squared = feature.planar_2 * feature.planar_2;
    
    // ========== 计算各方向的平移可观测性 ==========
    // 使用法向量与坐标轴的点乘（投影）
    // 点乘的绝对值越大，说明该方向的平移越容易被观测
    
    // X方向平移的可观测性
    // 如果法向量与X轴平行（点乘=1），则X平移被完全约束
    feature.tx_dot = planar_squared * 
        std::abs(feature.vectors.normalDirection.dot(axes.x));
    
    // Y方向平移的可观测性
    feature.ty_dot = planar_squared * 
        std::abs(feature.vectors.normalDirection.dot(axes.y));
    
    // Z方向平移的可观测性  
    feature.tz_dot = planar_squared * 
        std::abs(feature.vectors.normalDirection.dot(axes.z));
}

void LidarSLAM::analyzeFeatureObservability(pcaFeature &feature) {
    using QualityPair = std::pair<float, Feature_observability>;
    std::vector<QualityPair> rotation_quality = {
        {feature.rx_cross, Feature_observability::rx_cross},
        {feature.neg_rx_cross, Feature_observability::neg_rx_cross},
        {feature.ry_cross, Feature_observability::ry_cross},
        {feature.neg_ry_cross, Feature_observability::neg_ry_cross},
        {feature.rz_cross, Feature_observability::rz_cross},
        {feature.neg_rz_cross, Feature_observability::neg_rz_cross}
    };
    
    std::vector<QualityPair> trans_quality = {
        {feature.tx_dot, Feature_observability::tx_dot},
        {feature.ty_dot, Feature_observability::ty_dot},
        {feature.tz_dot, Feature_observability::tz_dot}
    };
    // Sort quality measures
    std::sort(rotation_quality.begin(), rotation_quality.end(), utils::compare_pair_first);
    std::sort(trans_quality.begin(), trans_quality.end(), utils::compare_pair_first);
    
    // Assign top observability measures
    feature.observability.at(0) = rotation_quality.at(0).second;
    feature.observability.at(1) = rotation_quality.at(1).second;
    feature.observability.at(2) = trans_quality.at(0).second;
    feature.observability.at(3) = trans_quality.at(1).second;
}


/**
 * @brief 计算特征对旋转运动的可观测性
 * 
 * 评估该平面特征能多大程度约束绕X、Y、Z轴的旋转。
 * 
 * @param feature 特征结构，存储计算结果
 * @param axes 当前LiDAR坐标系的三个轴在世界坐标系中的方向
 * 
 * 理论（基于刚体运动学）：
 * - 旋转运动在点p产生的线速度 v = ω × r
 * - 平面约束法向量方向的运动，因此约束能力 = |n · (ω × r)| = |ω · (r × n)|
 * - 叉乘r×n代表力矩方向，与旋转轴ω的点乘表示约束能力
 * 
 * 示例：
 * - 离旋转轴越远的平面，对该旋转的约束能力越强（力臂效应）
 * - 法向量与旋转引起的运动方向垂直时，无法约束该旋转
 */
void LidarSLAM::computeCrossProducts(pcaFeature &feature, const RotatedAxes &axes) {
    // ========== 计算力矩向量 ==========
    // 点的位置向量（相对于坐标原点）
    Eigen::Vector3f point(feature.pt.x, feature.pt.y, feature.pt.z);
    
    // 计算 r × n (位置向量叉乘法向量)
    // 这个叉乘向量代表了该平面特征对旋转运动的"力矩方向"
    Eigen::Vector3f cross = point.cross(feature.vectors.normalDirection);
    
    // ========== 投影到各旋转轴 ==========
    // Compute cross products with rotated axes
    // 将力矩向量投影到各个旋转轴上，得到约束能力
    
    // 对绕X轴旋转的约束能力（正负方向）
    feature.rx_cross = cross.dot(axes.x);
    feature.neg_rx_cross = -feature.rx_cross;  // 考虑旋转的两个方向
    
    // 对绕Y轴旋转的约束能力
    feature.ry_cross = cross.dot(axes.y);
    feature.neg_ry_cross = -feature.ry_cross;
    
    // 对绕Z轴旋转的约束能力（Yaw角）
    // 在走廊等环境中，这个值通常较小，导致Yaw不可观
    feature.rz_cross = cross.dot(axes.z);
    feature.neg_rz_cross = -feature.rz_cross;
}

void LidarSLAM::setPlaneResults(OptimizationParameter &result, const Eigen::Vector3d &mean, 
                               const Eigen::Vector3d &pInit, const Eigen::Vector3d &plane_normal, 
                               double negative_OA_dot_norm, const pcaFeature &feature, double fitQualityCoeff) {

   result.feature_type = FeatureType::PlaneFeature;
   result.feature = feature;
   result.match_result = MatchingResult::SUCCESS;
   result.Pvalue = mean;
   result.Xvalue = pInit;
   result.NormDir = plane_normal;
   result.negative_OA_dot_norm = negative_OA_dot_norm;
   result.TimeValue =static_cast<double>(1.0);  // TODO:should be the point cloud time
   result.residualCoefficient = fitQualityCoeff;
}   




bool LidarSLAM::initializeAndTransformPoint(const Point &p, 
                                          Eigen::Vector3d &pInit,
                                          Eigen::Vector3d &pFinal) {
    ComputePointInitAndFinalPose(MatchingMode::LOCALIZATION, p, pInit, pFinal);
    return true;
}

bool LidarSLAM::findNearestNeighbors(LocalMap &local_map,
                                    const Eigen::Vector3d &pFinal,
                                    std::vector<Point> &nearest_pts,
                                    std::vector<float> &nearest_dist,
                                    size_t requiredNearest,
                                    size_t min_neighbors,
                                    double square_max_dist,
                                    OptimizationParameter &result) {
    Point pFinal_query;
    pFinal_query.x = pFinal.x();
    pFinal_query.y = pFinal.y();
    pFinal_query.z = pFinal.z();

    bool found = local_map.nearestKSearchSurf(pFinal_query, nearest_pts,
                                            nearest_dist, requiredNearest);

    if (!found || nearest_pts.size() < min_neighbors) {
        result.match_result = MatchingResult::NOT_ENOUGH_NEIGHBORS;
        return false;
    }

    if (nearest_dist.back() > square_max_dist) {
        result.match_result = MatchingResult::NEIGHBORS_TOO_FAR;
        return false;
    }

    return true;
}

/**
 * @brief 通过PCA提取特征并验证几何结构（平面特征提取核心）
 * 
 * 这是提取"平面特征"和"边缘特征"的核心函数。
 * 通过主成分分析(PCA)分析邻近点的分布，识别局部几何结构。
 * 
 * @param nearest_pts 从地图中搜索到的K近邻点集
 * @param mean 输出的点集质心（平面/线的中心）
 * @param eigenvalues 输出的PCA特征值（降序排列：λ0≥λ1≥λ2）
 * @param eigenvectors 输出的PCA特征向量矩阵
 * @param result 优化参数结构，用于记录错误状态
 * @param feature_type 特征类型（平面或边缘）
 * 
 * 平面特征提取原理：
 * - 在点云的局部邻域执行PCA分析
 * - 计算协方差矩阵的特征值和特征向量
 * - 特征值的分布揭示了几何形状：
 *   * λ0≈λ1>>λ2: 平面结构（两个方向方差大，一个方向方差小）
 *   * λ0>>λ1≈λ2: 线性结构（一个方向方差大，两个方向方差小）
 * - 最小特征值对应的特征向量就是平面法向量
 * 
 * 特征提取流程：
 * 1. 原始点云 → featureExtraction提取特征点
 * 2. 特征点进入LidarSlam  
 * 3. 对每个特征点搜索地图中的K近邻
 * 4. 对邻域点执行PCA → 得到局部平面/线特征
 * 5. 建立特征点到平面/线的距离约束
 */
bool LidarSLAM::computePCAForFeature(const std::vector<Point> &nearest_pts,
                                  Eigen::Vector3d &mean,
                                  Eigen::Vector3d &eigenvalues,
                                  Eigen::Matrix3d &eigenvectors,
                                  OptimizationParameter &result,
                                  FeatureType feature_type) {

    // ========== 第一步：构建数据矩阵 ==========
    // 将K个邻近点的坐标存储为 N×3 矩阵
    Eigen::MatrixXd data(nearest_pts.size(), 3);
    for (size_t k = 0; k < nearest_pts.size(); k++) {
        const Point &pt = nearest_pts[k];
        data.row(k) << pt.x, pt.y, pt.z;
    }
    
    // ========== 第二步：执行PCA分析 ==========
    // 2. Compute PCA
    try {
        // ComputePCA会计算：
        // 1. 点集的质心 mean
        // 2. 去中心化后的协方差矩阵 C = (X-mean)^T * (X-mean) / N
        // 3. 协方差矩阵的特征值分解 C = V * Λ * V^T
        auto eig = utils::ComputePCA(data, mean);
        
        // 获取特征值和特征向量
        // 注意：Eigen库的特征值默认是升序排列的 λ2≥λ1≥λ0
        eigenvalues = eig.eigenvalues();   // [λ0(小), λ1(中), λ2(大)]
        eigenvectors = eig.eigenvectors(); // 列向量：[v0, v1, v2]
        
    } catch (const std::exception& e) {
        result.match_result = MatchingResult::INVAVLID_NUMERICAL;
        return false;
    }
    
    // ========== 第三步：验证几何结构的有效性 ==========
    // 根据特征类型检查特征值的分布，过滤不符合几何假设的点集
    
    if(feature_type == FeatureType::PlaneFeature){
        // A plane has two independent tangent directions. Its smallest
        // eigenvalue may be zero: rejecting that removes the best planes.
        // Test the second eigenvalue for line/point degeneracy instead.
        // Plane thickness is checked separately by point-to-plane distances.
        if (!eigenvalues.allFinite() || eigenvalues(1) < 1e-6 ||
            eigenvalues(2) <= 0.0 || eigenvalues(1) / eigenvalues(2) < 0.1) {
            result.match_result = MatchingResult::BAD_PCA_STRUCTURE;
            return false;
        }
    }else if(feature_type == FeatureType::EdgeFeature){
        // 边缘特征的验证条件：
        if(!eigenvalues.allFinite())
        {
            result.match_result = MatchingResult::INVAVLID_NUMERICAL;
            return false;
        }
        
        // λ2 (最大特征值) >> λ1 (中等特征值)：确保是明显的线性结构
        // LocalizationMinmumLineNeighborRejection通常等于K近邻数，这里作为倍数阈值
        if(eigenvalues(2) < LocalizationMinmumLineNeighborRejection * eigenvalues(1)){
            result.match_result = MatchingResult::BAD_PCA_STRUCTURE;
            return false;
        }

    }
    
    // ========== 补充说明 ==========
    // PCA提取的几何信息：
    // - eigenvectors.col(0): 最小方差方向（平面的法向量）
    // - eigenvectors.col(1): 中等方差方向（平面的第二主方向）  
    // - eigenvectors.col(2): 最大方差方向（平面的主方向，或线的方向）
    // - eigenvalues: 对应方向上的方差大小
    
    return true;
}

double LidarSLAM::computePlaneQualityMetrics(const std::vector<Point>& nearest_pts,
                                          Eigen::Vector3d &plane_normal,
                                          double &negative_OA_dot_norm,
                                          OptimizationParameter &result) {
    
    if (!plane_normal.allFinite() || !std::isfinite(negative_OA_dot_norm) ||
        plane_normal.norm() < 1e-12) {
        result.match_result = MatchingResult::INVAVLID_NUMERICAL;
        return 0.0;
    }

    double meanSquareDist = 0.0;
    const double max_point_distance = localMap.planeRes_ / 2.0;
    
    // 1. Compute mean square distance to plane
    for (const auto& pt : nearest_pts) {
        double point_to_plane_dist = std::abs(
            plane_normal.x() * pt.x + 
            plane_normal.y() * pt.y +
            plane_normal.z() * pt.z + 
            negative_OA_dot_norm
        );
        
        // 2. Check if point is too far from plane
        if (point_to_plane_dist > max_point_distance) {
            result.match_result = MatchingResult::MSE_TOO_LARGE;
            return 0.0;
        }
        
        meanSquareDist += point_to_plane_dist;
    }
    
    // 3. Compute average distance
    meanSquareDist /= nearest_pts.size();
    result.match_result = MatchingResult::SUCCESS;
    return meanSquareDist;
}


    void LidarSLAM::ResetDistanceParameters() {
        this->OptimizationData.clear();
        for (auto &ele : MatchRejectionHistogramLine) ele = 0;
        for (auto &ele : MatchRejectionHistogramPlane) ele = 0;
        for (auto &ele : PlaneFeatureHistogramObs) ele = 0;
    }

    /**
     * @brief 估计ICP配准的误差和不确定性（Alignment Risk Prediction核心函数）
     * 
     * 这是实现"为ICP算法提供对齐风险预测"的核心函数。
     * 通过计算优化问题的协方差矩阵，估计位姿估计的不确定性，
     * 从而预测ICP对齐的风险程度。
     * 
     * @param problem Ceres优化问题，包含所有的特征匹配约束
     * @param eigen_thresh 特征值阈值（用于退化检测）
     * @return RegistrationError 包含位置误差、方向误差及其协方差的估计
     * 
     * 技术要点：
     * 1. 利用Ceres的协方差估计功能计算优化后的参数不确定性
     * 2. 通过SVD分解协方差矩阵，获得主要的误差方向和大小
     * 3. 计算条件数(Condition Number)来评估问题的病态程度，预测对齐风险
     */
    LidarSLAM::RegistrationError LidarSLAM::EstimateRegistrationError(
            ceres::Problem &problem, const double eigen_thresh) {
        RegistrationError err;

        // ========== 第一步：配置协方差计算选项 ==========
        // Covariance computation options
        ceres::Covariance::Options covOptions;
        
        // 应用损失函数：在计算协方差时考虑鲁棒核函数的影响
        // 这能更真实地反映异常值对不确定性的贡献
        covOptions.apply_loss_function = true;
        
        // 使用稠密SVD算法：适用于小规模问题（6个自由度）
        // SVD能够稳定地处理可能的near-singular情况
        covOptions.algorithm_type = ceres::CovarianceAlgorithmType::DENSE_SVD;
        
        // 自动检测null space维度
        covOptions.null_space_rank = -1;
        
        // 使用2个线程加速计算
        covOptions.num_threads = 2;

        // ========== 第二步：计算6x6协方差矩阵 ==========
        // 创建协方差求解器
        ceres::Covariance covarianceSolver(covOptions);
        
        // 定义需要计算协方差的参数块
        std::vector<std::pair<const double *, const double *>> covarianceBlocks;
        const double *paramBlock = pose_parameters;  // pose_parameters是全局的7维位姿参数 [tx,ty,tz,qx,qy,qz,qw]
        
        // 添加参数块对，计算该块与自己的协方差
        covarianceBlocks.emplace_back(paramBlock, paramBlock);
        
        // 执行协方差计算
        covarianceSolver.Compute(covarianceBlocks, &problem);
        
        // 获取切空间(Tangent Space)中的协方差矩阵
        // 对于SE(3)，tangent space是6维的 [tx,ty,tz,rx,ry,rz]
        // 这里将四元数的不确定性映射到旋转向量的不确定性
        covarianceSolver.GetCovarianceBlockInTangentSpace(paramBlock, paramBlock,
                                                          err.Covariance.data());

        // ========== 第三步：分析位置不确定性 ==========
        // Estimate max position/orientation errors and directions from covariance
        
        // 提取协方差矩阵的左上3x3块，对应于平移部分的协方差
        // 对该矩阵进行特征值分解
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigPosition(err.Covariance.topLeftCorner<3, 3>());

        // 计算最大位置误差（取最大特征值的平方根）
        // eigenvalues()(2)是最大特征值，表示误差椭球的最长轴
        err.PositionError = std::sqrt(eigPosition.eigenvalues()(2));
        
        // 获取最大误差的方向（最大特征值对应的特征向量）
        // 这表示位姿估计在哪个方向上最不确定
        err.PositionErrorDirection = eigPosition.eigenvectors().col(2);
        
        // 计算位置的逆条件数 (Inverse Condition Number)
        // 条件数 = 最大特征值/最小特征值，衡量问题的病态程度
        // 逆条件数越接近0，表示某些方向上完全无法观测（退化）
        // 逆条件数越接近1，表示各方向观测性均衡良好
        err.PosInverseConditionNum = std::sqrt(eigPosition.eigenvalues()(0)) / std::sqrt(eigPosition.eigenvalues()(2));

        // ========== 第四步：分析姿态不确定性 ==========
        
        // 提取协方差矩阵的右下3x3块，对应于旋转部分的协方差
        // 对该矩阵进行特征值分解
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigOrientation(err.Covariance.bottomRightCorner<3, 3>());
        
        // 计算最大姿态误差（转换为角度）
        // 旋转向量的范数近似等于旋转角度（小角度假设）
        err.OrientationError = utils::Rad2Deg(std::sqrt(eigOrientation.eigenvalues()(2)));
        
        // 获取最大姿态误差的旋转轴方向
        err.OrientationErrorDirection = eigOrientation.eigenvectors().col(2);
        
        // 计算姿态的逆条件数
        // 用于检测旋转估计的退化情况（如在走廊等结构化环境中yaw角不可观）
        err.OriInverseConditionNum =
                std::sqrt(eigOrientation.eigenvalues()(0)) / std::sqrt(eigOrientation.eigenvalues()(2));

        // ========== 第五步：计算信息矩阵（协方差的逆）==========
        // 信息矩阵可用于后续的多传感器融合或图优化
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigPosition2(err.Covariance.inverse());

        return err;
    }
    
   void LidarSLAM::MannualYawCorrection()
   {
     
    Transformd last_current_T = last_T_w_lidar.inverse() * T_w_lidar;
    float translation_norm = last_current_T.pos.norm();

    double roll, pitch, yaw;
    tf2::Quaternion orientation(T_w_lidar.rot.x(), T_w_lidar.rot.y(), T_w_lidar.rot.z(),
                                    T_w_lidar.rot.w());
    tf2::Matrix3x3(orientation).getRPY(roll, pitch, yaw);
    
    tf2::Quaternion correct_orientation;

   
    double correct_yaw=yaw+translation_norm*OptSet.yaw_ratio*M_PI/180;
    correct_orientation.setRPY(roll, pitch, correct_yaw);
    
    Eigen::Quaterniond correct_rot;
    correct_rot= Eigen::Quaterniond(correct_orientation.w(), correct_orientation.x(), correct_orientation.y(),
                                correct_orientation.z());
    
    T_w_lidar.rot = correct_rot.normalized();
   }

   /**
    * @brief 估计LiDAR里程计的不确定性（Environmental Degeneracy Detection核心函数）
    * 
    * 这是实现"鲁棒检测环境退化"的核心函数。
    * 通过分析平面特征的可观测性分布，量化各个自由度的不确定性，
    * 从而检测环境的结构退化（如走廊、隧道等）。
    * 
    * 技术原理：
    * 1. 统计各个平面特征对6个自由度的可观测性贡献
    * 2. 通过直方图分析，识别哪些自由度缺乏足够的约束
    * 3. 量化不确定性：某方向观测越少，该方向不确定性越高
    * 4. 用于多传感器融合时的自适应权重调整
    * 
    * PlaneFeatureHistogramObs数组说明：
    * [0,1]: rx方向及其负方向的特征数量（绕X轴旋转）
    * [2,3]: ry方向及其负方向的特征数量（绕Y轴旋转）
    * [4,5]: rz方向及其负方向的特征数量（绕Z轴旋转）
    * [6]: 约束X平移的特征数量
    * [7]: 约束Y平移的特征数量
    * [8]: 约束Z平移的特征数量
    */
   void LidarSLAM::EstimateLidarUncertainty() {
        // ========== 第一步：计算平移方向的不确定性 ==========
        
        // 统计所有对平移有贡献的特征总数
        // 这些特征的法向量与各坐标轴有较大夹角，能够约束平移
        //uncertainty x
        double TotalTransFeature = PlaneFeatureHistogramObs.at(6) +    // 约束X的特征
                                   PlaneFeatureHistogramObs.at(7) +    // 约束Y的特征
                                   PlaneFeatureHistogramObs.at(8);     // 约束Z的特征
        
        // 计算X方向的不确定性
        // 原理：如果约束X平移的特征占比低，说明X方向观测不足
        // 乘以3是归一化因子，使不确定性范围在[0,3]
        // 例如：如果只有1/3的特征约束X，则uncertaintyX=1.0（高不确定性）
        //uncertainty x
        double uncertaintyX = (PlaneFeatureHistogramObs.at(6) / TotalTransFeature) * 3;
        lidarOdomUncer.uncertainty_x = std::min(uncertaintyX, 1.0);  // 截断到[0,1]

        // 计算Y方向的不确定性
        // 在走廊环境中，Y方向（侧向）往往缺乏约束，uncertaintyY会较高
        //uncertainty y
        double uncertaintyY = (PlaneFeatureHistogramObs.at(7) / TotalTransFeature) * 3;
        lidarOdomUncer.uncertainty_y = std::min(uncertaintyY, 1.0);

        // 计算Z方向的不确定性
        // 在平坦地面上，Z方向通常有良好约束，uncertaintyZ会较低
        //uncertainty Z
        double uncertaintyZ = (PlaneFeatureHistogramObs.at(8) / TotalTransFeature) * 3;
        lidarOdomUncer.uncertainty_z = std::min(uncertaintyZ, 1.0);

        // ========== 第二步：计算旋转方向的不确定性 ==========
        
        // 统计所有对旋转有贡献的特征总数
        // 这些特征通过点与法向量的叉乘，能够约束旋转
        double TotalRotationFeature = PlaneFeatureHistogramObs.at(0) +
                                      PlaneFeatureHistogramObs.at(1) +
                                      PlaneFeatureHistogramObs.at(2) +
                                      PlaneFeatureHistogramObs.at(3) +
                                      PlaneFeatureHistogramObs.at(4) +
                                      PlaneFeatureHistogramObs.at(5);

        // 计算Roll角（绕X轴旋转）的不确定性
        // 将正负两个方向的特征合并统计
        //uncertainty roll
        double uncertaintyRoll =
                (PlaneFeatureHistogramObs.at(0) + PlaneFeatureHistogramObs.at(1)) / TotalRotationFeature * 3;
        lidarOdomUncer.uncertainty_roll = std::min(uncertaintyRoll, 1.0);

        // 计算Pitch角（绕Y轴旋转）的不确定性
        //uncertainty pitch
        double uncertaintyPitch =
                (PlaneFeatureHistogramObs.at(2) + PlaneFeatureHistogramObs.at(3)) / TotalRotationFeature * 3;
        lidarOdomUncer.uncertainty_pitch = std::min(uncertaintyPitch, 1.0);

        // 计算Yaw角（绕Z轴旋转）的不确定性
        // 在结构化环境（走廊、隧道）中，Yaw角常常不可观（高不确定性）
        // 这是最常见的退化情况
        //uncertainty yaw
        double uncertaintyYaw =
                (PlaneFeatureHistogramObs.at(4) + PlaneFeatureHistogramObs.at(5)) / TotalRotationFeature * 3;
        lidarOdomUncer.uncertainty_yaw = std::min(uncertaintyYaw, 1.0);

        // ========== 第三步：处理特殊情况 ==========
        
        // 如果完全没有有效特征，将所有不确定性设为0
        // 这通常表示初始化阶段或传感器故障
        if(TotalTransFeature==0 || TotalRotationFeature==0)
        {
          lidarOdomUncer.uncertainty_x=0;
          lidarOdomUncer.uncertainty_y=0;
          lidarOdomUncer.uncertainty_z=0;
          lidarOdomUncer.uncertainty_roll=0;
          lidarOdomUncer.uncertainty_pitch=0;
          lidarOdomUncer.uncertainty_yaw=0;   
        }

        // ========== 第四步：发布不确定性信息 ==========
        
        // 将不确定性信息发布到ROS话题，供可视化或其他模块使用
        publishUncertainty(lidarOdomUncer.uncertainty_x, lidarOdomUncer.uncertainty_y, lidarOdomUncer.uncertainty_z,
                                     lidarOdomUncer.uncertainty_roll, lidarOdomUncer.uncertainty_pitch, lidarOdomUncer.uncertainty_yaw);

        // ========== 第五步：保存到统计信息 ==========
        
        // 将不确定性记录到统计结构中，用于调试和分析
        stats.uncertainty_x=lidarOdomUncer.uncertainty_x;
        stats.uncertainty_y=lidarOdomUncer.uncertainty_y;
        stats.uncertainty_z=lidarOdomUncer.uncertainty_z;
        stats.uncertainty_roll=lidarOdomUncer.uncertainty_roll;
        stats.uncertainty_pitch=lidarOdomUncer.uncertainty_pitch;
        stats.uncertainty_yaw=lidarOdomUncer.uncertainty_yaw;

        // ========== 第六步：退化判断逻辑（已注释） ==========
        
        // 下面是原始的退化判断代码（已被注释）
        // 可以根据不确定性阈值来判断是否发生退化
        // 退化标志isDegenerate会影响多传感器融合的权重分配
        
        // 判断规则示例：
        // 1. 如果某个平移方向的不确定性过低（< 0.2），说明该方向退化
        // 2. 或者如果某方向的有效特征数过少（< 10-20），也判断为退化
        
        // if (lidarOdomUncer.uncertainty_x<0.2 or lidarOdomUncer.uncertainty_y<0.1 or lidarOdomUncer.uncertainty_z<0.2) {
        //     isDegenerate = true;

        // }else if (PlaneFeatureHistogramObs.at(6)<20 or PlaneFeatureHistogramObs.at(7)<10 or PlaneFeatureHistogramObs.at(8)<10)
        // {
        //     isDegenerate = true;   
        // }
        // else {
        //     isDegenerate = false;
        // }
    }

    void LidarSLAM::publishUncertainty(double uncer_x, double uncer_y, double uncer_z,
        double uncer_roll, double uncer_pitch, double uncer_yaw)
    {

        std_msgs::msg::Float32 uncertainty_x;
        uncertainty_x.data = uncer_x;
        pubUncertaintyX->publish(uncertainty_x);

        std_msgs::msg::Float32 uncertainty_y;
        uncertainty_y.data = uncer_y;
        pubUncertaintyY->publish(uncertainty_y);

        std_msgs::msg::Float32 uncertainty_z;
        uncertainty_z.data = uncer_z;
        pubUncertaintyZ->publish(uncertainty_z);

        std_msgs::msg::Float32 uncertainty_roll;
        uncertainty_roll.data = uncer_roll;
        pubUncertaintyRoll->publish(uncertainty_roll);

        std_msgs::msg::Float32 uncertainty_pitch;
        uncertainty_pitch.data = uncer_pitch;
        pubUncertaintyPitch->publish(uncertainty_pitch);

        std_msgs::msg::Float32 uncertainty_yaw;
        uncertainty_yaw.data = uncer_yaw;
        pubUncertaintyYaw->publish(uncertainty_yaw);

    };

} /* super_odometry */
