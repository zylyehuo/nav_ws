// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <chrono>
#include <limits>
#include <unistd.h>
#include <Python.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "preprocess.h"
#include "resume_support.hpp"
#include "relocalization_icp.hpp"
#include "occupancy_grid_2d.hpp"
#include "map_bundle.hpp"
#include "parameter_snapshot.hpp"
#include <boost/filesystem.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <yaml-cpp/yaml.h>
#include <std_msgs/msg/string.hpp>
#include <ikd-Tree/ikd_Tree.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
bool    is_first_lidar = true;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<double>                     preprocess_time_buffer;
double current_preprocess_time = 0.0;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

bool input_time_advances(double timestamp, double previous, const char *sensor)
{
    if (std::isfinite(timestamp) && timestamp > previous)
        return true;
    static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("laser_mapping"), warning_clock, 5000,
        "Dropping duplicate/out-of-order %s timestamp %.6f (last %.6f). "
        "Use only one publisher per input topic; restart mapping when restarting a bag.",
        sensor, timestamp, previous);
    return false;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg)
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    const double cur_time = p_pre->process(msg, ptr);
    if (ptr->empty())
    {
        mtx_buffer.unlock();
        return;
    }
    if (!is_first_lidar && !input_time_advances(cur_time, last_timestamp_lidar, "LiDAR"))
    {
        // The EKF and map cannot be rewound by clearing only their input queues.
        mtx_buffer.unlock();
        return;
    }
    if (is_first_lidar)
    {
        is_first_lidar = false;
    }

    lidar_buffer.push_back(ptr);
    time_buffer.push_back(cur_time);
    last_timestamp_lidar = cur_time;
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    preprocess_time_buffer.push_back(s_plot11[scan_count]);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg) 
{
    mtx_buffer.lock();
    double cur_time = get_time_sec(msg->header.stamp);
    double preprocess_start_time = omp_get_wtime();
    scan_count ++;
    if (!is_first_lidar && !input_time_advances(cur_time, last_timestamp_lidar, "LiDAR"))
    {
        mtx_buffer.unlock();
        return;
    }
    if(is_first_lidar)
    {
        is_first_lidar = false;
    }
    last_timestamp_lidar = cur_time;
    
    if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
    {
        printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar);
    }

    if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar - last_timestamp_imu) > 1 && !imu_buffer.empty())
    {
        timediff_set_flg = true;
        timediff_lidar_wrt_imu = last_timestamp_lidar + 0.1 - last_timestamp_imu;
        printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(last_timestamp_lidar);
    
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    preprocess_time_buffer.push_back(s_plot11[scan_count]);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
{
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
    

    msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        rclcpp::Time(timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp));
    }

    double timestamp = get_time_sec(msg->header.stamp);

    mtx_buffer.lock();

    if (!input_time_advances(timestamp, last_timestamp_imu, "IMU"))
    {
        mtx_buffer.unlock();
        return;
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        meas.lidar_beg_time = time_buffer.front();
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            std::cerr << "Too few input point cloud!\n";
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = get_time_sec(imu_buffer.front()->header.stamp);
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = get_time_sec(imu_buffer.front()->header.stamp);
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    current_preprocess_time = preprocess_time_buffer.front();
    preprocess_time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

std::unique_ptr<fastlio::MapArchive> map_archive;
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = fastlio::map_frame;
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    /*
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
    */
}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = fastlio::map_frame;
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap)
{
    if (!map_archive || map_archive->cloud().empty()) return;
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(map_archive->cloud(), msg);
    msg.header.stamp = get_ros_time(lidar_end_time);
    msg.header.frame_id = fastlio::map_frame;
    pubLaserCloudMap->publish(msg);
}

void archive_current_scan()
{
    for (const auto &point : feats_down_body->points) {
        PointType world{};
        pointBodyToWorld(&point, &world);
        map_archive->add(world.x, world.y, world.z, world.intensity);
    }
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped, std::unique_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
    odomAftMapped.header.frame_id = fastlio::map_frame;
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    pubOdomAftMapped->publish(odomAftMapped);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = fastlio::map_frame;
    trans.child_frame_id = "body";
    trans.header.stamp = get_ros_time(lidar_end_time);
    trans.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    tf_br->sendTransform(trans);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = fastlio::map_frame;

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        // ROS_WARN("No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

class LaserMappingNode : public rclcpp::Node
{
public:
    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.effect_map_en", false);
        this->declare_parameter<bool>("publish.map_en", false);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", root_dir + "PCD/output.pcd");
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<bool>("common.lidar_qos_reliable", false);
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.5);
        this->declare_parameter<double>("filter_size_map", 0.5);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", AVIA);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("point_filter_num", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("timing_log_enable", false);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<int>("pcd_save.interval", -1);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R", vector<double>());

        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.effect_map_en", effect_pub_en, false);
        this->get_parameter_or<bool>("publish.map_en", map_pub_en, false);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, root_dir + "PCD/output.pcd");
        // Relative output paths belong to the source package's PCD directory,
        // independent of the directory from which ros2 launch was invoked.
        if (!map_file_path.empty() && map_file_path.front() != '/') {
            map_file_path = root_dir + "PCD/" + map_file_path;
            this->set_parameter(rclcpp::Parameter("map_file_path", map_file_path));
        }
        map_directory_ = declare_parameter<string>("map_save.directory", "");
        map_directory_explicit_ = !map_directory_.empty();
        if (map_directory_.empty())
            map_directory_ = (boost::filesystem::path(map_file_path).parent_path() / "maps").string();
        else if (map_directory_.front() != '/')
            map_directory_ = root_dir + "PCD/" + map_directory_;
        set_parameter(rclcpp::Parameter("map_save.directory", map_directory_));
        this->get_parameter_or<string>("common.lid_topic", lid_topic, "/livox/lidar");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_corner",filter_size_corner_min,0.5);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.5);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.5);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind, 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type, AVIA);
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS, 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit, US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE, 10);
        this->get_parameter_or<int>("point_filter_num", p_pre->point_filter_num, 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
        this->get_parameter_or<bool>("timing_log_enable", timing_log_enabled_, false);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<int>("pcd_save.interval", pcd_save_interval, -1);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R", extrinR, vector<double>());

        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type %d", p_pre->lidar_type);

        path.header.stamp = this->get_clock()->now();
        path.header.frame_id =fastlio::map_frame;

        // /*** variables definition ***/
        // int effect_feat_num = 0, frame_num = 0;
        // double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
        // bool flg_EKF_converged, EKF_stop_flg = 0;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));
        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));

        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
        p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        map_archive.reset(new fastlio::MapArchive(filter_size_map_min));
        fastlio::Grid2DConfig grid_config;
        if (declare_parameter<bool>("mapping_2d.enabled", false)) {
            auto &c=grid_config;
            c.min_height=declare_parameter<double>("mapping_2d.min_height", -0.2);
            c.max_height=declare_parameter<double>("mapping_2d.max_height", 0.2);
            c.min_range=declare_parameter<double>("mapping_2d.min_range", 0.3);
            c.max_range=declare_parameter<double>("mapping_2d.max_range", 10.0);
            c.voxel_size=declare_parameter<double>("mapping_2d.voxel_size", 0.1);
            c.resolution=declare_parameter<double>("mapping_2d.resolution", 0.1);
            c.angle_resolution_deg=declare_parameter<double>("mapping_2d.angle_resolution_deg", 0.5);
            c.body_box_enabled=declare_parameter<bool>("mapping_2d.body_box.enabled", false);
            const auto box_min=declare_parameter<std::vector<double>>("mapping_2d.body_box.min", {-0.5,-0.5,-0.5});
            const auto box_max=declare_parameter<std::vector<double>>("mapping_2d.body_box.max", {0.5,0.5,0.5});
            if (box_min.size()!=3 || box_max.size()!=3)
                throw std::runtime_error("mapping_2d.body_box.min/max require [x,y,z] in the body (IMU) frame");
            c.body_box_min=V3D(box_min[0],box_min[1],box_min[2]);
            c.body_box_max=V3D(box_max[0],box_max[1],box_max[2]);
            const int max_cells=declare_parameter<int>("mapping_2d.max_cells", 16000000);
            if (max_cells<4096) throw std::runtime_error("mapping_2d.max_cells must be at least 4096");
            c.max_cells=static_cast<std::size_t>(max_cells);
            grid_2d_=std::make_unique<fastlio::OccupancyGrid2D>(c);
        }
        body_box_marker_=make_body_box_marker(grid_config);
        resume_mode_ = this->declare_parameter<bool>("resume.enabled", false);
        resume_waiting_ = resume_mode_;
        resume_stationary_duration_ = this->declare_parameter<double>("resume.stationary_duration", 1.0);
        resume_max_gyro_ = this->declare_parameter<double>("resume.max_gyro", 0.1);
        resume_max_accel_variation_ = this->declare_parameter<double>("resume.max_accel_variation", 0.05);
        resume_timeout_ = declare_parameter<double>("resume.timeout", 30.0);
        resume_icp_config_.match_distance = declare_parameter<double>("resume.match_distance", 0.5);
        resume_icp_config_.min_overlap = declare_parameter<double>("resume.min_overlap", 0.3);
        resume_icp_config_.max_iterations = declare_parameter<int>("resume.icp_max_iterations", 20);
        resume_icp_config_.max_rmse = declare_parameter<double>("resume.icp_max_rmse", 0.15);
        resume_icp_config_.max_translation = declare_parameter<double>("resume.max_translation_correction", 1.0);
        resume_icp_config_.max_rotation_deg = declare_parameter<double>("resume.max_rotation_correction_deg", 15.0);
        resume_icp_config_.min_eigenvalue_ratio = declare_parameter<double>("resume.min_eigenvalue_ratio", 1e-4);
        auto resume_map_path = this->declare_parameter<string>("resume.map_path", "");
        const auto requested_map_id = declare_parameter<int64_t>("resume.map_id", 0);
        if (requested_map_id < 0 ||
            static_cast<uint64_t>(requested_map_id) > std::numeric_limits<uint32_t>::max())
            throw std::runtime_error("resume.map_id must be between 0 and 4294967295");
        if (resume_waiting_ && requested_map_id != 0) {
            const auto selected = fastlio::bundle_map_by_id(map_directory_, static_cast<uint32_t>(requested_map_id));
            if (!resume_map_path.empty()) {
                const auto identity = fastlio::identify_map_bundle(resume_map_path);
                if (identity.empty() || identity.at("map_id").get<uint64_t>() != static_cast<uint64_t>(requested_map_id) ||
                    boost::filesystem::weakly_canonical(map_directory_) !=
                        boost::filesystem::path(identity.at("map_root").get<std::string>()))
                    throw std::runtime_error("resume.map_path does not belong to the requested resume.map_id and map_directory");
            } else {
                resume_map_path = selected;
            }
            this->set_parameter(rclcpp::Parameter("resume.map_path", resume_map_path));
        }
        if (resume_waiting_ && resume_map_path.empty()) {
            resume_map_path = fastlio::latest_bundle_map(map_directory_);
            if (resume_map_path.empty()) resume_map_path = root_dir + "PCD/output.pcd";
            this->set_parameter(rclcpp::Parameter("resume.map_path", resume_map_path));
        }
        if (resume_waiting_) {
            if (!(resume_stationary_duration_ >= 0.5 && resume_stationary_duration_ <= 10 &&
                  resume_max_gyro_ > 0 && resume_max_accel_variation_ > 0 &&
                  std::isfinite(resume_max_gyro_) && std::isfinite(resume_max_accel_variation_) &&
                  std::isfinite(resume_timeout_) && resume_timeout_ > 0 &&
                  std::isfinite(resume_icp_config_.match_distance) && resume_icp_config_.match_distance > 0 &&
                  resume_icp_config_.min_overlap > 0 && resume_icp_config_.min_overlap <= 1 &&
                  resume_icp_config_.max_iterations > 0 && resume_icp_config_.max_iterations <= 100 &&
                  std::isfinite(resume_icp_config_.max_rmse) && resume_icp_config_.max_rmse > 0 &&
                  std::isfinite(resume_icp_config_.max_translation) && resume_icp_config_.max_translation > 0 &&
                  resume_icp_config_.max_rotation_deg > 0 && resume_icp_config_.max_rotation_deg <= 180 &&
                  resume_icp_config_.min_eigenvalue_ratio > 0 && resume_icp_config_.min_eigenvalue_ratio < 1))
                throw std::runtime_error("Invalid resume thresholds");
            resume_has_metadata_ = map_archive->load(resume_map_path, resume_metadata_);
            const auto identity = fastlio::identify_map_bundle(resume_map_path);
            if (!identity.empty()) {
                const auto owner = identity.at("map_root").get<std::string>();
                if (map_directory_explicit_ &&
                    boost::filesystem::weakly_canonical(map_directory_) != boost::filesystem::path(owner))
                    throw std::runtime_error("Resume map belongs to a different map_directory; use its original catalog to preserve the map ID");
                map_directory_ = owner;
                set_parameter(rclcpp::Parameter("map_save.directory", map_directory_));
                update_map_id_ = identity.at("map_id").get<uint32_t>();
                RCLCPP_INFO(get_logger(), "Resuming map ID %u; saves will update this ID in %s.",
                    update_map_id_, map_directory_.c_str());
            } else {
                RCLCPP_INFO(get_logger(), "Legacy resume PCD has no map ID; its first save will register one, then reuse it.");
            }
            if (resume_has_metadata_ &&
                (!resume_metadata_.extrinsic_R.isApprox(Lidar_R_wrt_IMU, 1e-4) ||
                 (resume_metadata_.extrinsic_T - Lidar_T_wrt_IMU).norm() > 1e-4))
                throw std::runtime_error("Resume map extrinsics differ from mapping.extrinsic_R/T");
            if (!resume_has_metadata_)
                RCLCPP_WARN(get_logger(), "Legacy PCD has no .pcd.yaml metadata; saved-pose relocalization will fail because no body pose is available.");
            if (grid_2d_) {
                const auto hash=resume_has_metadata_ ?
                    YAML::LoadFile(resume_map_path+".yaml")["pcd_fingerprint"].as<std::string>() : "";
                if (grid_2d_->load(resume_map_path, hash))
                    RCLCPP_INFO(get_logger(), "Restored 2D grid and fixed gravity frame from %s.state",
                        fastlio::OccupancyGrid2D::prefix(resume_map_path).c_str());
                else
                    RCLCPP_WARN(get_logger(), "No 2D state alongside old PCD; 2D mapping will start from new observations after relocalization.");
            }
            PointVector points;
            points.reserve(map_archive->cloud().size());
            for (const auto &p : map_archive->cloud()) {
                PointType point{}; point.x=p.x; point.y=p.y; point.z=p.z; point.intensity=p.intensity;
                points.push_back(point);
            }
            ikdtree.set_downsample_param(filter_size_map_min);
            ikdtree.Build(points);
            RCLCPP_INFO(get_logger(), "Loaded %zu map voxels. Keep stationary during saved-pose point-to-plane relocalization.",
                map_archive->cloud().size());
        }

        /*** debug record ***/
        // FILE *fp;
        string pos_log_dir = root_dir + "/Log/pos_log.txt";
        fp = fopen(pos_log_dir.c_str(),"w");

        // ofstream fout_pre, fout_out, fout_dbg;
        fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
        fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
        fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
        if (fout_pre && fout_out)
            cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
        else
            cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

        /*** ROS subscribe initialization ***/
        if (p_pre->lidar_type == AVIA)
        {
            sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, 20, livox_pcl_cbk);
        }
        else
        {
            auto lidar_qos = rclcpp::SensorDataQoS();
            if (this->get_parameter("common.lidar_qos_reliable").as_bool())
                lidar_qos.reliable();
            sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_qos, standard_pcl_cbk);
        }
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS().keep_last(200), imu_cbk);
        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 20);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 20);
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 20);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", rclcpp::QoS(1).transient_local());
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry", 20);
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        pub_body_box_=create_publisher<visualization_msgs::msg::Marker>("/body_box",rclcpp::QoS(1).transient_local());
        if (grid_2d_) {
            pub_grid_2d_=create_publisher<nav_msgs::msg::OccupancyGrid>("/map_2d",rclcpp::QoS(1).transient_local());
            pub_slice_=create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_slice",rclcpp::QoS(2));
            pub_slice_2d_=create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_slice_2d",rclcpp::QoS(2));
            grid_tf_=std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
            publish_grid_transform();
            publish_grid_2d();
        }

        //------------------------------------------------------------------------------------------------------
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
        timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LaserMappingNode::timer_callback, this));

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
        map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this));

        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));

        pub_mapping_status_ = create_publisher<std_msgs::msg::String>("/mapping_status", rclcpp::QoS(1).transient_local());
        publish_mapping_status(resume_waiting_ ? "waiting_for_relocalization" : "mapping");
        pub_relocalization_status_ = create_publisher<std_msgs::msg::String>(
            "/relocalization_status", rclcpp::QoS(1).transient_local());
        relocalization_result_srv_ = create_service<std_srvs::srv::Trigger>("relocalization_result",
            [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr response) {
                response->success = resume_state_ == "succeeded";
                response->message = relocalization_status().dump();
            });
        // Deferred response keeps lidar/IMU callbacks and the deadline timer running
        // on the single-threaded executor while this service awaits a real result.
        relocalize_srv_ = create_service<std_srvs::srv::Trigger>("relocalize",
            [this](std::shared_ptr<rmw_request_id_t> header,
                   std_srvs::srv::Trigger::Request::SharedPtr) {
                if (!resume_mode_ || !resume_waiting_ || pending_resume_request_) {
                    std_srvs::srv::Trigger::Response response;
                    response.success = resume_state_ == "succeeded";
                    auto result = relocalization_status();
                    if (pending_resume_request_) {
                        response.success = false;
                        result["detail"] = "Another relocalize request is already waiting for a result.";
                    }
                    response.message = result.dump();
                    relocalize_srv_->send_response(*header, response);
                    return;
                }
                pending_resume_request_ = header;
                if (!resume_attempt_active_) begin_relocalization();
            });
        resume_deadline_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {
            if (resume_attempt_active_ && std::chrono::steady_clock::now() >= resume_deadline_)
                finish_relocalization(false, "Relocalization timed out: " + resume_detail_);
        });
        if (resume_mode_) begin_relocalization();
        else publish_relocalization_status();
        if (resume_waiting_ && map_pub_en) publish_map(pubLaserCloudMap_);
        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

    // Called after spin returns, while the node and its map archive still exist.
    // Disk I/O is not performed inside the signal handler.
    bool save_on_shutdown()
    {
        if (!pcd_save_en || !last_map_metadata_.has_saved_pose) return true;
        if (last_saved_pose_time_ == last_map_metadata_.saved_pose_time) return true;
        auto response = std::make_shared<std_srvs::srv::Trigger::Response>();
        map_save_callback(std::make_shared<std_srvs::srv::Trigger::Request>(), response);
        return response->success;
    }

    ~LaserMappingNode()
    {
        fout_out.close();
        fout_pre.close();
        fclose(fp);
    }

private:
    static visualization_msgs::msg::Marker make_body_box_marker(const fastlio::Grid2DConfig &config)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id="body";
        // Zero stamp requests the latest transform; frame_locked keeps the box on the vehicle.
        marker.ns="body_box";
        marker.id=0;
        marker.type=visualization_msgs::msg::Marker::LINE_LIST;
        marker.action=config.body_box_enabled ? visualization_msgs::msg::Marker::ADD :
                                               visualization_msgs::msg::Marker::DELETE;
        marker.pose.orientation.w=1.0;
        marker.scale.x=0.03; // line width in meters
        marker.color.g=1.0f;
        marker.color.b=1.0f;
        marker.color.a=1.0f;
        marker.frame_locked=true;
        if (!config.body_box_enabled) return marker;
        // A corner's three bits select its x/y/z bound. Each edge changes one bit.
        marker.points.reserve(24);
        for (int corner=0; corner<8; ++corner) for (int axis=0; axis<3; ++axis) {
            if (corner & (1<<axis)) continue;
            for (int vertex : {corner, corner | (1<<axis)}) {
                geometry_msgs::msg::Point point;
                point.x=(vertex & 1) ? config.body_box_max.x() : config.body_box_min.x();
                point.y=(vertex & 2) ? config.body_box_max.y() : config.body_box_min.y();
                point.z=(vertex & 4) ? config.body_box_max.z() : config.body_box_min.z();
                marker.points.push_back(point);
            }
        }
        return marker;
    }

    void publish_grid_transform()
    {
        if (!grid_2d_ || !grid_2d_->initialized() || grid_tf_sent_) return;
        geometry_msgs::msg::TransformStamped tf;
        tf.header.stamp=now(); tf.header.frame_id=fastlio::map_frame; tf.child_frame_id="map_2d";
        const auto &t=grid_2d_->translation();
        tf.transform.translation.x=t.x(); tf.transform.translation.y=t.y(); tf.transform.translation.z=t.z();
        const Eigen::Quaterniond q(grid_2d_->rotation());
        tf.transform.rotation.x=q.x(); tf.transform.rotation.y=q.y();
        tf.transform.rotation.z=q.z(); tf.transform.rotation.w=q.w();
        grid_tf_->sendTransform(tf); grid_tf_sent_=true;
    }

    void update_grid_2d()
    {
        if (!grid_2d_) return;
        fastlio::OccupancyGrid2D::Cloud slice, projected;
        const Eigen::Matrix3d rotation=(state_point.rot*state_point.offset_R_L_I).toRotationMatrix();
        const Eigen::Vector3d origin=state_point.pos+state_point.rot*state_point.offset_T_L_I;
        if (!grid_2d_->insert(*feats_undistort, rotation, origin, V3D(state_point.grav), slice, projected,
                            state_point.offset_R_L_I.toRotationMatrix(), state_point.offset_T_L_I))
            RCLCPP_WARN_THROTTLE(get_logger(), resume_warning_clock_, 5000,
                "2D insertion skipped: grid extent exceeds mapping_2d.max_cells or state is invalid.");
        publish_grid_transform();
        grid_stamp_=get_ros_time(lidar_end_time);
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(slice,msg); msg.header.frame_id=fastlio::map_frame; msg.header.stamp=grid_stamp_;
        pub_slice_->publish(msg);
        pcl::toROSMsg(projected,msg); msg.header.frame_id="map_2d"; msg.header.stamp=grid_stamp_;
        pub_slice_2d_->publish(msg);
    }

    void publish_grid_2d()
    {
        if (!grid_2d_ || !grid_2d_->initialized() || !grid_2d_->width()) return;
        nav_msgs::msg::OccupancyGrid msg;
        msg.header.frame_id="map_2d";
        msg.header.stamp=grid_stamp_;
        msg.info.resolution=grid_2d_->resolution();
        msg.info.width=grid_2d_->width(); msg.info.height=grid_2d_->height();
        msg.info.origin.position.x=grid_2d_->min_x()*grid_2d_->resolution();
        msg.info.origin.position.y=grid_2d_->min_y()*grid_2d_->resolution();
        msg.info.origin.orientation.w=1;
        msg.data=grid_2d_->occupancy();
        // Explicit trinary values are usable by navigation's static costmap directly.
        for (auto &v : msg.data) v = v < 0 ? -1 : (v >= 65 ? 100 : (v <= 35 ? 0 : -1));
        pub_grid_2d_->publish(msg);
    }

    void publish_mapping_status(const std::string &status)
    {
        std_msgs::msg::String msg;
        msg.data = status;
        pub_mapping_status_->publish(msg);
    }

    nlohmann::json relocalization_status() const
    {
        return {{"state", resume_state_}, {"success", resume_state_ == "succeeded"},
                {"detail", resume_detail_}, {"source", resume_source_}, {"map_id", update_map_id_},
                {"overlap", resume_match_result_.overlap}, {"rmse", resume_match_result_.rmse},
                {"correspondences", resume_match_result_.correspondences},
                {"iterations", resume_match_result_.iterations}};
    }

    void publish_relocalization_status()
    {
        std_msgs::msg::String message;
        message.data = relocalization_status().dump();
        pub_relocalization_status_->publish(message);
    }

    void finish_relocalization(bool success, const std::string &detail)
    {
        resume_attempt_active_ = false;
        resume_state_ = success ? "succeeded" : "failed";
        resume_detail_ = detail;
        publish_relocalization_status();
        if (pending_resume_request_) {
            std_srvs::srv::Trigger::Response response;
            response.success = success;
            response.message = relocalization_status().dump();
            auto request = pending_resume_request_;
            pending_resume_request_.reset();
            relocalize_srv_->send_response(*request, response);
        }
        if (!success)
            RCLCPP_WARN_THROTTLE(get_logger(), resume_warning_clock_, 2000,
                "Relocalization rejected: %s", detail.c_str());
    }

    void begin_relocalization()
    {
        resume_match_result_ = fastlio::RelocalizationResult{};
        resume_source_ = "saved";
        resume_attempt_active_ = true;
        resume_state_ = "waiting";
        resume_detail_ = "Waiting for current lidar and stationary IMU data.";
        resume_deadline_ = std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(resume_timeout_));
        if (!resume_metadata_.has_saved_pose) {
            finish_relocalization(false, "This map has no saved body pose; create and save a map with the current version before resuming.");
            return;
        }
        publish_relocalization_status();
    }

    void try_resume_mapping()
    {
        // Consume synchronized input without propagating the filter or modifying either map.
        for (const auto &imu : Measures.imu) resume_imu_window_.push_back(imu);
        const double cutoff = Measures.lidar_end_time - resume_stationary_duration_ - 0.05;
        while (!resume_imu_window_.empty() &&
               rclcpp::Time(resume_imu_window_.front()->header.stamp).seconds() < cutoff)
            resume_imu_window_.pop_front();
        if (!resume_attempt_active_) return;
        if (std::chrono::steady_clock::now() >= resume_deadline_) {
            finish_relocalization(false, "Relocalization timed out: " + resume_detail_);
            return;
        }
        // Historical pose is only a spatial seed; never forge a current timestamp for it.
        M3D rotation = resume_metadata_.saved_rotation;
        V3D position = resume_metadata_.saved_position;
        std::string imu_reason;
        bool imu_ready = false;
        if (Measures.imu.empty()) {
            imu_reason = "no IMU samples for this scan";
        } else {
            const double lag = Measures.lidar_end_time - rclcpp::Time(Measures.imu.back()->header.stamp).seconds();
            if (lag > 0.05)
                imu_reason = "latest IMU is " + std::to_string(lag) + " s behind scan end (limit 0.05 s)";
            else
                imu_ready = fastlio::stationary_window(resume_imu_window_, resume_stationary_duration_,
                    resume_max_gyro_, resume_max_accel_variation_, &imu_reason);
        }
        if (!imu_ready) {
            resume_detail_ = "Waiting for stationary IMU: " + imu_reason;
            RCLCPP_WARN_THROTTLE(get_logger(), resume_warning_clock_, 5000,
                "%s. Keep stationary for %.1f seconds of sensor data.",
                resume_detail_.c_str(), resume_stationary_duration_);
            return;
        }
        V3D mean_acc = V3D::Zero();
        for (const auto &imu : resume_imu_window_) {
            const auto &a = imu->linear_acceleration;
            mean_acc += V3D(a.x,a.y,a.z);
        }
        const auto gravity_agrees = [this, &mean_acc](const M3D &orientation) {
            const V3D measured = -orientation * mean_acc.normalized();
            return !resume_has_metadata_ ||
                measured.dot(resume_metadata_.gravity.normalized()) >= std::cos(10.0 * PI_M / 180.0);
        };
        if (!gravity_agrees(rotation)) {
            finish_relocalization(false, "Initial orientation disagrees with saved map gravity by more than 10 degrees.");
            return;
        }
        downSizeFilterSurf.setInputCloud(Measures.lidar);
        downSizeFilterSurf.filter(*feats_down_body);
        resume_state_ = "matching";
        resume_detail_ = "Matching current lidar to the old map with point-to-plane ICP.";
        publish_relocalization_status();
        resume_match_result_ = fastlio::refine_relocalization_pose(*feats_down_body, ikdtree,
            Lidar_R_wrt_IMU, Lidar_T_wrt_IMU, rotation, position, resume_icp_config_);
        if (std::chrono::steady_clock::now() >= resume_deadline_) {
            finish_relocalization(false, "Relocalization timed out during point-to-plane matching.");
            return;
        }
        if (!resume_match_result_.success) {
            finish_relocalization(false, resume_match_result_.message);
            return;
        }
        rotation = resume_match_result_.rotation;
        position = resume_match_result_.position;
        if (!gravity_agrees(rotation)) {
            finish_relocalization(false, "Matched orientation disagrees with saved map gravity by more than 10 degrees.");
            return;
        }
        MeasureGroup initialization = Measures;
        initialization.imu = resume_imu_window_;
        const V3D measured_gravity = -rotation * mean_acc.normalized() * G_m_s2;
        const V3D gravity = resume_has_metadata_ ? resume_metadata_.gravity : measured_gravity;
        p_imu->InitializeAtPose(initialization, rotation, position, gravity, kf);
        auto covariance = kf.get_P();
        geometry_msgs::msg::PoseWithCovarianceStamped refined_pose;
        const Eigen::Quaterniond quaternion(rotation);
        refined_pose.pose.pose.orientation.x = quaternion.x();
        refined_pose.pose.pose.orientation.y = quaternion.y();
        refined_pose.pose.pose.orientation.z = quaternion.z();
        refined_pose.pose.pose.orientation.w = quaternion.w();
        covariance.topLeftCorner<6,6>() = fastlio::filter_pose_covariance(refined_pose);
        covariance.block<3,3>(12,12) = M3D::Identity() * 0.01;
        kf.change_P(covariance);
        state_point = kf.get_x();
        capture_map_pose();
        first_lidar_time = Measures.lidar_beg_time;
        p_imu->first_lidar_time = first_lidar_time;
        flg_first_scan = false;
        Localmap_Initialized = false;
        resume_waiting_ = false;
        resume_imu_window_.clear();
        publish_mapping_status("mapping");
        finish_relocalization(true, "Point-to-plane relocalization succeeded; continuing mapping.");
        RCLCPP_INFO(get_logger(), "Relocalization accepted: body=(%.3f, %.3f, %.3f), overlap=%.1f%%, RMSE=%.4f m. Continuing mapping.",
            position.x(), position.y(), position.z(), 100*resume_match_result_.overlap, resume_match_result_.rmse);
        // The accepted static scan anchors the IMU clock; normal deskew starts on the next scan.
    }

    void capture_map_pose()
    {
        // Store pose and time together only at an accepted map frame. A skipped scan
        // may have propagated state_point already and must not replace this snapshot.
        last_map_metadata_.extrinsic_R = state_point.offset_R_L_I.toRotationMatrix();
        last_map_metadata_.extrinsic_T = state_point.offset_T_L_I;
        last_map_metadata_.gravity = state_point.grav;
        last_map_metadata_.has_saved_pose = true;
        last_map_metadata_.saved_rotation = state_point.rot.toRotationMatrix();
        last_map_metadata_.saved_position = state_point.pos;
        last_map_metadata_.saved_pose_time = Measures.lidar_end_time;
    }

    void timer_callback()
    {
        const auto processing_start = std::chrono::steady_clock::now();
        if(sync_packages(Measures))
        {
            const auto log_frame_timing = [this, processing_start]() {
                if (!timing_log_enabled_) return;
                const double process_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - processing_start).count();
                const double pre_ms = current_preprocess_time * 1000.0;
                RCLCPP_INFO(this->get_logger(),
                    "Frame processing time: %.2f ms", pre_ms + process_ms);
            };
            if (resume_waiting_) {
                try_resume_mapping();
                log_frame_timing();
                return;
            }
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                log_frame_timing();
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                log_frame_timing();
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                    if (map_pub_en || pcd_save_en) archive_current_scan();
                    update_grid_2d();
                    capture_map_pose();
                }
                log_frame_timing();
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                log_frame_timing();
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);
            if (!body_tf_ready_) {
                body_tf_ready_=true;
                pub_body_box_->publish(body_box_marker_);
            }

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            if (map_pub_en || pcd_save_en) archive_current_scan();
            update_grid_2d();
            capture_map_pose();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath_);
            if (scan_pub_en)      publish_frame_world(pubLaserCloudFull_);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body_);
            if (effect_pub_en) publish_effect_world(pubLaserCloudEffect_);
            // if (map_pub_en) publish_map(pubLaserCloudMap_);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                if (!timing_log_enabled_)
                    printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
            log_frame_timing();
        }
    }

    void map_publish_callback()
    {
        const auto lidar_publishers = this->count_publishers(lid_topic);
        const auto imu_publishers = this->count_publishers(imu_topic);
        if (lidar_publishers > 1 || imu_publishers > 1)
        {
            static rclcpp::Clock warning_clock(RCL_STEADY_TIME);
            RCLCPP_ERROR_THROTTLE(this->get_logger(), warning_clock, 5000,
                "Multiple input publishers: %s=%zu, %s=%zu. Stop duplicate bag players/drivers. "
                "Use only one bag player or hardware driver for each input topic.",
                lid_topic.c_str(), lidar_publishers, imu_topic.c_str(), imu_publishers);
        }
        if (map_pub_en) publish_map(pubLaserCloudMap_);
        publish_grid_2d();
        // Before localization, body has no transform into the old map.
        // Publishing markers then only fills RViz's transform-filter queue.
        if (body_tf_ready_) pub_body_box_->publish(body_box_marker_);
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        RCLCPP_INFO(this->get_logger(), "Saving map under %s (update ID: %u; 0 creates a map)...",
            map_directory_.c_str(), update_map_id_);
        res->success = false;
        if (!pcd_save_en) { res->message = "Map save disabled."; return; }
        if (resume_waiting_) { res->message = "Still waiting for relocalization."; return; }
        try {
            if (!last_map_metadata_.has_saved_pose)
                throw std::runtime_error("No accepted mapping pose is available yet.");
            const auto metadata = last_map_metadata_;
            auto result = fastlio::save_map_bundle(map_directory_,
                boost::filesystem::path(map_file_path).filename().string(), grid_2d_ != nullptr,
                [this, &metadata](const std::string &pcd) {
                    map_archive->save(pcd, metadata);
                    if (grid_2d_)
                        grid_2d_->save(pcd, YAML::LoadFile(pcd + ".yaml")["pcd_fingerprint"].as<std::string>());
                    const auto parameters = get_parameters(list_parameters({}, 0).names);
                    fastlio::save_parameter_snapshot(
                        (boost::filesystem::path(pcd).parent_path() / "mapping_config.yaml").string(), parameters);
                }, update_map_id_);
            if (resume_mode_) update_map_id_ = result.at("map_id").get<uint32_t>();
            result["map_root"] = boost::filesystem::absolute(map_directory_).string();
            result["detail"] = "Map bundle saved and registered.";
            res->message = result.dump();
            res->success = true;
            last_saved_pose_time_ = metadata.saved_pose_time;
            RCLCPP_INFO(get_logger(), "Map saved: %s", res->message.c_str());
        } catch (const std::exception &e) {
            res->message = e.what();
            RCLCPP_ERROR(get_logger(), "Map save failed: %s", res->message.c_str());
        }
    }

private:
    double last_saved_pose_time_ = -1.0;
    std::string map_directory_;
    bool map_directory_explicit_ = false, resume_mode_ = false;
    uint32_t update_map_id_ = 0;
    std::unique_ptr<fastlio::OccupancyGrid2D> grid_2d_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> grid_tf_;
    bool grid_tf_sent_=false;
    builtin_interfaces::msg::Time grid_stamp_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_grid_2d_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_slice_, pub_slice_2d_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_body_box_;
    visualization_msgs::msg::Marker body_box_marker_;
    bool body_tf_ready_ = false;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_mapping_status_;
    std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> resume_imu_window_;
    fastlio::MapMetadata resume_metadata_, last_map_metadata_;
    fastlio::RelocalizationConfig resume_icp_config_;
    fastlio::RelocalizationResult resume_match_result_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_relocalization_status_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr relocalize_srv_, relocalization_result_srv_;
    std::shared_ptr<rmw_request_id_t> pending_resume_request_;
    rclcpp::TimerBase::SharedPtr resume_deadline_timer_;
    std::chrono::steady_clock::time_point resume_deadline_;
    std::string resume_source_ = "none", resume_state_ = "disabled";
    std::string resume_detail_ = "Relocalization is only available in resume mode.";
    bool resume_attempt_active_ = false;
    double resume_timeout_;
    bool resume_waiting_ = false, resume_has_metadata_ = false;
    rclcpp::Clock resume_warning_clock_{RCL_STEADY_TIME};
    double resume_stationary_duration_, resume_max_gyro_;
    double resume_max_accel_variation_;

    bool effect_pub_en = false, map_pub_en = false;
    bool timing_log_enabled_ = false;
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};

    FILE *fp;
    ofstream fout_pre, fout_out, fout_dbg;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);

    // Use rclcpp signal handling: ros2 launch may forward SIGINT again.
    // A custom handler calling global shutdown would restore SIG_DFL too early.

    try {
        auto node = std::make_shared<LaserMappingNode>();
        rclcpp::spin(node);
        if (!node->save_on_shutdown()) {
            rclcpp::shutdown();
            return 1;
        }
    } catch (const std::exception &e) {
        RCLCPP_FATAL(rclcpp::get_logger("laser_mapping"), "%s", e.what());
        rclcpp::shutdown();
        return 1;
    }

    if (rclcpp::ok())
        rclcpp::shutdown();
    // The complete map bundle was saved through the same path as /map_save.

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
