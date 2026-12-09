/*
 * BSD 3-Clause License

 *  Copyright (c) 2025, Dongjiao He
 *  All rights reserved.
 *
 *  Author: Dongjiao HE <hdj65822@connect.hku.hk>
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Universitaet Bremen nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 */

#include "parameters.h"

typename curvefitter::TrajectoryManager<4>::Ptr traj_manager = std::make_shared<curvefitter::TrajectoryManager<4>>();
bool is_first_frame = true;
double lidar_end_time = 0.0, first_lidar_time = 0.0, time_con = 0.0;
double last_timestamp_lidar = -1.0, last_timestamp_imu = -1.0;
int pcd_index = 0;
IVoxType::Options ivox_options_;
int ivox_nearby_type = 6;

std::vector<curvefitter::PoseData> pose_graph_key_pose;
std::vector<double> pose_time_vector;
std::vector<std::vector<Eigen::Vector3d> > LiDAR_points;
int points_num;
double map_time;
state_output state_out;
std::string lid_topic, imu_topic;
bool prop_at_freq_of_imu = true, check_satu = true, con_frame = false;
bool space_down_sample = true, publish_odometry_without_downsample = false;
int  init_map_size = 10, con_frame_num = 1;
double match_s = 81, satu_acc, satu_gyro;
float  plane_thr = 0.1f;
double filter_size_surf_min = 0.5, filter_size_map_min = 0.5, fov_deg = 180;
// double cube_len = 2000; 
float  DET_RANGE = 450;
bool   imu_en = true;
bool   init_with_imu = true;
double imu_time_inte = 0.005, gnss_ekf_noise = 0.01;
double laser_point_cov = 0.01, acc_norm;
double vel_cov, acc_cov_input, gyr_cov_input;
double gyr_cov_output, acc_cov_output, b_gyr_cov, b_acc_cov;
double imu_meas_acc_cov, imu_meas_omg_cov; 
int    lidar_type, pcd_save_interval;
int    gt_file_type;
std::vector<double> gravity_init, gravity;
std::vector<double> extrinT(3, 0.0), extrinT_gnss(3, 0.0);
std::vector<double> extrinR(9, 0.0), extrinR_gnss(9, 0.0);
std::vector<double> ppp_anc(3, 0.0);
bool   runtime_pos_log, pcd_save_en, path_en;
bool   scan_pub_en, scan_body_pub_en;
shared_ptr<Preprocess> p_pre;
// shared_ptr<LI_Init> Init_LI;
shared_ptr<ImuProcess> p_imu;
shared_ptr<GNSSProcess> p_gnss;
shared_ptr<NMEAProcess> p_nmea;
double time_update_last = 0.0, time_current = 0.0, time_predict_last_const = 0.0, t_last = 0.0;

std::string pcd_dir; 
std::string pcd_name; 
std::string gnss_ephem_topic, gnss_glo_ephem_topic, gnss_meas_topic, gnss_iono_params_topic;
std::string gt_fname, ephem_fname, ppp_fname;
std::string gnss_tp_info_topic, local_trigger_info_topic, rtk_pvt_topic, rtk_lla_topic;
std::string nmea_meas_topic;
std::vector<double> default_gnss_iono_params(8, 0.0);
double gnss_local_time_diff = 18.0;
bool next_pulse_time_valid = false, update_gnss = false, update_nmea = false;
bool time_diff_valid = false, is_first_gnss = true, is_first_nmea;
double latest_gnss_time = -1, next_pulse_time = 0.0, last_nmea_time = -1; 
double time_diff_gnss_local = 0.0, time_diff_nmea_local = 0.0;
bool gnss_local_online_sync = true, nolidar = false; 
double li_init_gyr_cov = 0.1, li_init_acc_cov = 0.1, lidar_time_inte = 0.1, first_imu_time = 0.0;
int orig_odom_freq = 10;
double online_refine_time = 20.0; //unit: s
bool GNSS_ENABLE = true;
bool NMEA_ENABLE = true;
bool dyn_filter = false;
double dyn_filter_resolution = 1.0;
Eigen::Matrix3d Rot_gnss_init(Eye3d);
std::vector<Eigen::Vector3d> est_poses;
std::vector<Eigen::Vector3d> local_poses;
std::vector<Eigen::Matrix3d> local_rots;
std::vector<double> time_frame;

MeasureGroup Measures;

ofstream fout_out, fout_rtk, fout_global, fout_ppp; 

void readParameters(rclcpp::Node::SharedPtr &node)
{
  p_pre.reset(new Preprocess());
//   Init_LI.reset(new LI_Init());
  p_imu.reset(new ImuProcess());
  p_gnss.reset(new GNSSProcess());
  p_nmea.reset(new NMEAProcess());
  node->declare_parameter("prop_at_freq_of_imu", true);
  node->declare_parameter("check_satu", true);
  node->declare_parameter("init_map_size", 100);
  node->declare_parameter("space_down_sample", true);
  node->declare_parameter("mapping.satu_acc", 3.0);
  node->declare_parameter("mapping.satu_gyro", 35.0);
  node->declare_parameter("mapping.acc_norm", 1.0);
  node->declare_parameter("mapping.plane_thr", 0.05);
  node->declare_parameter("point_filter_num", 2);
  node->declare_parameter("common.lid_topic", "/livox/lidar");
  node->declare_parameter("common.imu_topic", "/livox/imu");
  node->declare_parameter("common.con_frame", false);
  node->declare_parameter("common.con_frame_num", 1);
  node->declare_parameter("filter_size_surf", 0.5);
  node->declare_parameter("filter_size_map", 0.5);
  node->declare_parameter("mapping.det_range", 300.0);
  node->declare_parameter("mapping.fov_degree", 180.0);
  node->declare_parameter("mapping.imu_en", true);
  node->declare_parameter("mapping.init_with_imu", true);
  node->declare_parameter("mapping.imu_time_inte", 0.005);
  node->declare_parameter("mapping.lidar_meas_cov", 0.1);
  node->declare_parameter("mapping.acc_cov_input", 0.1);
  node->declare_parameter("mapping.vel_cov", 20.0);
  node->declare_parameter("mapping.gyr_cov_input", 0.1);
  node->declare_parameter("mapping.gyr_cov_output", 0.1);
  node->declare_parameter("mapping.acc_cov_output", 0.1);
  node->declare_parameter("mapping.b_gyr_cov", 0.0001);
  node->declare_parameter("mapping.b_acc_cov", 0.0001);
  node->declare_parameter("mapping.imu_meas_acc_cov", 0.1);
  node->declare_parameter("mapping.imu_meas_omg_cov", 0.1);
  node->declare_parameter("preprocess.blind", 1.0);
  node->declare_parameter("preprocess.det_range", 1.0);
  node->declare_parameter("preprocess.lidar_type", 1);
  node->declare_parameter("gnss.gt_file_type", 1);
  node->declare_parameter("preprocess.scan_line", 16);
  node->declare_parameter("preprocess.scan_rate", 10);
  node->declare_parameter("preprocess.timestamp_unit", 1);
  node->declare_parameter("mapping.match_s", 81.0);
  node->declare_parameter("mapping.gravity", std::vector<double>());
  node->declare_parameter("mapping.gravity_init", std::vector<double>());
  node->declare_parameter("mapping.extrinsic_T", std::vector<double>());
  node->declare_parameter("nmea.ppp_anc", std::vector<double>());
  node->declare_parameter("mapping.extrinsic_R", std::vector<double>());
  node->declare_parameter("odometry.publish_odometry_without_downsample", false);
  node->declare_parameter("publish.path_en", true);
  node->declare_parameter("publish.scan_publish_en", true);
  node->declare_parameter("publish.scan_bodyframe_pub_en", true);
  node->declare_parameter("runtime_pos_log_enable", false);
  node->declare_parameter("pcd_save.pcd_save_en", false);
  node->declare_parameter<std::string>("map_path","not_set");
  node->declare_parameter<std::string>("map_name","not_set.pcd");
  node->declare_parameter("pcd_save.interval", -1);
  node->declare_parameter("mapping.lidar_time_inte", 0.1);
  node->declare_parameter("mapping.dyn_filter", true);
  node->declare_parameter("mapping.dyn_filter_resolution", 0.1);
  node->declare_parameter("gnss.gnss_ekf_noise", 0.01);
  node->declare_parameter("gnss.gnss_extrinsic_T", std::vector<double>());
  node->declare_parameter("gnss.gnss_extrinsic_R", std::vector<double>());

  prop_at_freq_of_imu = node->get_parameter("prop_at_freq_of_imu").as_bool();
  check_satu = node->get_parameter("check_satu").as_bool();
  init_map_size = node->get_parameter("init_map_size").as_int();
  space_down_sample = node->get_parameter("space_down_sample").as_bool();
  satu_acc = node->get_parameter("mapping.satu_acc").as_double();
  satu_gyro = node->get_parameter("mapping.satu_gyro").as_double();
  acc_norm = node->get_parameter("mapping.acc_norm").as_double();
  plane_thr = node->get_parameter("mapping.plane_thr").as_double();
  p_pre->point_filter_num = node->get_parameter("point_filter_num").as_int();
  lid_topic = node->get_parameter("common.lid_topic").as_string();
  imu_topic = node->get_parameter("common.imu_topic").as_string();
  con_frame = node->get_parameter("common.con_frame").as_bool();
  con_frame_num = node->get_parameter("common.con_frame_num").as_int();
  filter_size_surf_min = node->get_parameter("filter_size_surf").as_double();
  filter_size_map_min = node->get_parameter("filter_size_map").as_double();
  DET_RANGE = node->get_parameter("mapping.det_range").as_double();
  fov_deg = node->get_parameter("mapping.fov_degree").as_double();
  imu_en = node->get_parameter("mapping.imu_en").as_bool();
  init_with_imu = node->get_parameter("mapping.init_with_imu").as_bool();
  imu_time_inte = node->get_parameter("mapping.imu_time_inte").as_double();
  laser_point_cov = node->get_parameter("mapping.lidar_meas_cov").as_double();
  acc_cov_input = node->get_parameter("mapping.acc_cov_input").as_double();
  vel_cov = node->get_parameter("mapping.vel_cov").as_double();
  gyr_cov_input = node->get_parameter("mapping.gyr_cov_input").as_double();
  gyr_cov_output = node->get_parameter("mapping.gyr_cov_output").as_double();
  acc_cov_output = node->get_parameter("mapping.acc_cov_output").as_double();
  b_gyr_cov = node->get_parameter("mapping.b_gyr_cov").as_double();
  b_acc_cov = node->get_parameter("mapping.b_acc_cov").as_double();
  imu_meas_acc_cov = node->get_parameter("mapping.imu_meas_acc_cov").as_double();
  imu_meas_omg_cov = node->get_parameter("mapping.imu_meas_omg_cov").as_double();
  p_pre->blind = node->get_parameter("preprocess.blind").as_double();
  p_pre->det_range = node->get_parameter("preprocess.det_range").as_double();
  lidar_type = node->get_parameter("preprocess.lidar_type").as_int();
  gt_file_type = node->get_parameter("gnss.gt_file_type").as_int();
  p_pre->N_SCANS = node->get_parameter("preprocess.scan_line").as_int();
  p_pre->SCAN_RATE = node->get_parameter("preprocess.scan_rate").as_int();
  p_pre->time_unit = node->get_parameter("preprocess.timestamp_unit").as_int();
  match_s = node->get_parameter("mapping.match_s").as_double();
  gravity = node->get_parameter("mapping.gravity").as_double_array();
  gravity_init = node->get_parameter("mapping.gravity_init").as_double_array();
  extrinT = node->get_parameter("mapping.extrinsic_T").as_double_array();
  ppp_anc = node->get_parameter("nmea.ppp_anc").as_double_array();
  extrinR = node->get_parameter("mapping.extrinsic_R").as_double_array();
  publish_odometry_without_downsample = node->get_parameter("odometry.publish_odometry_without_downsample").as_bool();
  path_en = node->get_parameter("publish.path_en").as_bool();
  scan_pub_en = node->get_parameter("publish.scan_publish_en").as_bool();
  scan_body_pub_en = node->get_parameter("publish.scan_bodyframe_pub_en").as_bool();
  runtime_pos_log = node->get_parameter("runtime_pos_log_enable").as_bool();
  pcd_save_en = node->get_parameter("pcd_save.pcd_save_en").as_bool();
  pcd_dir = node->get_parameter("map_path").as_string();
  pcd_name = node->get_parameter("map_name").as_string();
  pcd_save_interval = node->get_parameter("pcd_save.interval").as_int();
  lidar_time_inte = node->get_parameter("mapping.lidar_time_inte").as_double();
  dyn_filter = node->get_parameter("mapping.dyn_filter").as_bool();
  dyn_filter_resolution = node->get_parameter("mapping.dyn_filter_resolution").as_double();
  gnss_ekf_noise = node->get_parameter("gnss.gnss_ekf_noise").as_double();
  extrinT_gnss = node->get_parameter("gnss.gnss_extrinsic_T").as_double_array();
  extrinR_gnss = node->get_parameter("gnss.gnss_extrinsic_R").as_double_array();

  node->declare_parameter("mapping.ivox_grid_resolution", 0.2); ivox_options_.resolution_ = node->get_parameter("mapping.ivox_grid_resolution").as_double();
  node->declare_parameter("ivox_nearby_type", 18); ivox_nearby_type = node->get_parameter("ivox_nearby_type").as_int();
  if (ivox_nearby_type == 0) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
  } else if (ivox_nearby_type == 6) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
  } else if (ivox_nearby_type == 18) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  } else if (ivox_nearby_type == 26) {
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
  } else {
    LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
    ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
  }
    p_imu->gravity_ << VEC_FROM_ARRAY(gravity);
    node->declare_parameter("gnss.gnss_enable", false); GNSS_ENABLE = node->get_parameter("gnss.gnss_enable").as_bool();
    cout << "gnss enable:" << GNSS_ENABLE << endl;
    if (GNSS_ENABLE)
    {
        node->declare_parameter("gnss.psr_dopp_weight", 10.0); p_gnss->relative_sqrt_info = node->get_parameter("gnss.psr_dopp_weight").as_double();
        node->declare_parameter("gnss.cp_weight", 0.1); p_gnss->cp_weight = node->get_parameter("gnss.cp_weight").as_double();
        node->declare_parameter("gnss.outlier_rejection", false); p_gnss->p_assign->outlier_rej = node->get_parameter("gnss.outlier_rejection").as_bool();
        node->declare_parameter("gnss.gnss_ephem_topic", "/ublox_driver/ephem"); gnss_ephem_topic = node->get_parameter("gnss.gnss_ephem_topic").as_string();
        node->declare_parameter("gnss.gnss_glo_ephem_topic", "/ublox_driver/glo_ephem"); gnss_glo_ephem_topic = node->get_parameter("gnss.gnss_glo_ephem_topic").as_string();
        node->declare_parameter("gnss.gnss_meas_topic", "/ublox_driver/range_meas"); gnss_meas_topic = node->get_parameter("gnss.gnss_meas_topic").as_string();
        node->declare_parameter("gnss.ephem_file_name", "BRDM00DLR_S_20221870000_01D_MN.rnx"); ephem_fname = node->get_parameter("gnss.ephem_file_name").as_string();
        node->declare_parameter("gnss.gt_file_name", "UrbanNav_TST_GT_raw.txt"); gt_fname = node->get_parameter("gnss.gt_file_name").as_string();
        node->declare_parameter("nmea.ppp_file_name", "TST.pos"); ppp_fname = node->get_parameter("nmea.ppp_file_name").as_string();
        node->declare_parameter("gnss.gnss_iono_params_topic", "/ublox_driver/iono_params"); gnss_iono_params_topic = node->get_parameter("gnss.gnss_iono_params_topic").as_string();
        node->declare_parameter("gnss.rtk_pvt_topic", "/ublox_driver/receiver_pvt"); rtk_pvt_topic = node->get_parameter("gnss.rtk_pvt_topic").as_string();
        node->declare_parameter("gnss.rtk_lla_topic", "/ublox_driver/receiver_lla"); rtk_lla_topic = node->get_parameter("gnss.rtk_lla_topic").as_string();
        node->declare_parameter("gnss.gnss_tp_info_topic", "/ublox_driver/time_pulse_info"); gnss_tp_info_topic = node->get_parameter("gnss.gnss_tp_info_topic").as_string();
        node->declare_parameter("gnss.gnss_iono_default_parameters", std::vector<double>()); default_gnss_iono_params = node->get_parameter("gnss.gnss_iono_default_parameters").as_double_array();
        p_gnss->gravity_init << VEC_FROM_ARRAY(gravity);
        node->declare_parameter("gnss.gnss_local_online_sync", false); gnss_local_online_sync = node->get_parameter("gnss.gnss_local_online_sync").as_bool();
        if (gnss_local_online_sync)
        {
            node->declare_parameter("gnss.local_trigger_info_topic", "/external_trigger"); local_trigger_info_topic = node->get_parameter("gnss.local_trigger_info_topic").as_string();
        }
        else
        {
            node->declare_parameter("gnss.gnss_local_time_diff", 18.0); gnss_local_time_diff = node->get_parameter("gnss.gnss_local_time_diff").as_double();
            time_diff_gnss_local = gnss_local_time_diff;
        }
        node->declare_parameter("gnss.gnss_elevation_thres", 30.0); p_gnss->p_assign->gnss_elevation_threshold = node->get_parameter("gnss.gnss_elevation_thres").as_double();
        node->declare_parameter("gnss.prior_noise", 0.010); p_gnss->p_assign->prior_noise = node->get_parameter("gnss.prior_noise").as_double();
        node->declare_parameter("gnss.marg_noise", 0.010); p_gnss->p_assign->marg_noise = node->get_parameter("gnss.marg_noise").as_double();
        node->declare_parameter("gnss.b_acc_noise", 0.10); p_gnss->pre_integration->acc_w = node->get_parameter("gnss.b_acc_noise").as_double();
        node->declare_parameter("gnss.b_omg_noise", 0.10); p_gnss->pre_integration->gyr_w = node->get_parameter("gnss.b_omg_noise").as_double();
        node->declare_parameter("gnss.acc_noise", 0.10); p_gnss->pre_integration->acc_n = node->get_parameter("gnss.acc_noise").as_double();
        node->declare_parameter("gnss.omg_noise", 0.10); p_gnss->pre_integration->gyr_n = node->get_parameter("gnss.omg_noise").as_double();
        node->declare_parameter("gnss.ddt_noise", 0.10); p_gnss->p_assign->ddt_noise = node->get_parameter("gnss.ddt_noise").as_double();
        node->declare_parameter("gnss.dt_noise", 0.10); p_gnss->p_assign->dt_noise = node->get_parameter("gnss.dt_noise").as_double();
        node->declare_parameter("gnss.psr_dopp_noise", 0.1); p_gnss->p_assign->psr_dopp_noise = node->get_parameter("gnss.psr_dopp_noise").as_double();
        node->declare_parameter("gnss.odo_noise", 0.1); p_gnss->p_assign->odo_noise = node->get_parameter("gnss.odo_noise").as_double();
        node->declare_parameter("gnss.grav_noise", 0.1); p_gnss->p_assign->grav_noise = node->get_parameter("gnss.grav_noise").as_double();
        node->declare_parameter("gnss.cp_noise", 0.1); p_gnss->p_assign->cp_noise = node->get_parameter("gnss.cp_noise").as_double();
        node->declare_parameter("gnss.gnss_psr_std_thres", 2.0); p_gnss->p_assign->gnss_psr_std_threshold = node->get_parameter("gnss.gnss_psr_std_thres").as_double();
        node->declare_parameter("gnss.gnss_dopp_std_thres", 2.0); p_gnss->p_assign->gnss_dopp_std_threshold = node->get_parameter("gnss.gnss_dopp_std_thres").as_double();
        node->declare_parameter("gnss.gnss_cp_std_thres", 2.0); p_gnss->p_assign->gnss_cp_std_threshold = node->get_parameter("gnss.gnss_cp_std_thres").as_double();
        p_gnss->p_assign->gnss_cp_std_threshold /= 0.004;
        node->declare_parameter("gnss.gnss_cp_time_thres", 2.0); p_gnss->gnss_cp_time_threshold = node->get_parameter("gnss.gnss_cp_time_thres").as_double();
        node->declare_parameter("gnss.gtsam_variable_thres", 200); p_gnss->delete_thred = node->get_parameter("gnss.gtsam_variable_thres").as_int();
        node->declare_parameter("gnss.gtsam_marg_variable_thres", 1); p_gnss->p_assign->marg_thred = node->get_parameter("gnss.gtsam_marg_variable_thres").as_int();
        node->declare_parameter("gnss.outlier_thres", 0.1); p_gnss->p_assign->outlier_thres = node->get_parameter("gnss.outlier_thres").as_double();
        node->declare_parameter("gnss.outlier_thres_init", 0.1); p_gnss->p_assign->outlier_thres_init = node->get_parameter("gnss.outlier_thres_init").as_double();
        node->declare_parameter("gnss.gnss_sample_period", 0.1); p_gnss->gnss_sample_period = node->get_parameter("gnss.gnss_sample_period").as_double();
        node->declare_parameter("gnss.nolidar", false); nolidar = node->get_parameter("gnss.nolidar").as_bool(); // not ready yet. only for information. when this value is true, ligo becomes a system fusing only IMU and GNSS
        node->declare_parameter("gnss.ephem_from_rinex", false); p_gnss->p_assign->ephem_from_rinex = node->get_parameter("gnss.ephem_from_rinex").as_bool();
        node->declare_parameter("gnss.obs_from_rinex", false); p_gnss->p_assign->obs_from_rinex = node->get_parameter("gnss.obs_from_rinex").as_bool();
        node->declare_parameter("gnss.pvt_is_gt", false); p_gnss->p_assign->pvt_is_gt = node->get_parameter("gnss.pvt_is_gt").as_bool();
        node->declare_parameter("gnss.window_size", 2); p_gnss->wind_size = node->get_parameter("gnss.window_size").as_int();
        p_gnss->p_assign->initNoises();
    }
    else
    {
        node->declare_parameter("gnss.rtk_pvt_topic", "/ublox_driver/receiver_pvt"); rtk_pvt_topic = node->get_parameter("gnss.rtk_pvt_topic").as_string();
    }
    node->declare_parameter("nmea.nmea_enable", false); NMEA_ENABLE = node->get_parameter("nmea.nmea_enable").as_bool();
    cout << "nmea enable:" << NMEA_ENABLE << endl;
    if (NMEA_ENABLE)
    {
        node->declare_parameter("gnss.outlier_rejection", false); p_nmea->p_assign->outlier_rej = node->get_parameter("gnss.outlier_rejection").as_bool();
        node->declare_parameter("nmea.nmea_weight", 0.1); p_nmea->nmea_weight = node->get_parameter("nmea.nmea_weight").as_double();
        node->declare_parameter("nmea.posit_odo_topic", "/mavros/local_position/odom"); nmea_meas_topic = node->get_parameter("nmea.posit_odo_topic").as_string();
        p_nmea->gravity_init << VEC_FROM_ARRAY(gravity);
        node->declare_parameter("nmea.nmea_local_time_diff", 0.0); time_diff_nmea_local = node->get_parameter("nmea.nmea_local_time_diff").as_double();
        node->declare_parameter("gnss.prior_noise", 0.010); p_nmea->p_assign->prior_noise = node->get_parameter("gnss.prior_noise").as_double();
        node->declare_parameter("gnss.marg_noise", 0.010); p_nmea->p_assign->marg_noise = node->get_parameter("gnss.marg_noise").as_double();
        node->declare_parameter("gnss.b_acc_noise", 0.10); p_nmea->pre_integration->acc_w = node->get_parameter("gnss.b_acc_noise").as_double();
        node->declare_parameter("gnss.b_omg_noise", 0.10); p_nmea->pre_integration->gyr_w = node->get_parameter("gnss.b_omg_noise").as_double();
        node->declare_parameter("gnss.acc_noise", 0.10); p_nmea->pre_integration->acc_n = node->get_parameter("gnss.acc_noise").as_double();
        node->declare_parameter("gnss.omg_noise", 0.10); p_nmea->pre_integration->gyr_n = node->get_parameter("gnss.omg_noise").as_double();
        node->declare_parameter("nmea.rot_noise", 1.0); p_nmea->p_assign->rot_noise = node->get_parameter("nmea.rot_noise").as_double();
        node->declare_parameter("nmea.vel_noise", 1.0); p_nmea->p_assign->vel_noise = node->get_parameter("nmea.vel_noise").as_double();
        node->declare_parameter("gnss.odo_noise", 0.1); p_nmea->p_assign->odo_noise = node->get_parameter("gnss.odo_noise").as_double();
        node->declare_parameter("gnss.grav_noise", 0.1); p_nmea->p_assign->grav_noise = node->get_parameter("gnss.grav_noise").as_double();
        node->declare_parameter("nmea.pos_noise", 0.1); p_nmea->p_assign->pos_noise = node->get_parameter("nmea.pos_noise").as_double();
        node->declare_parameter("gnss.gtsam_variable_thres", 200); p_nmea->delete_thred = node->get_parameter("gnss.gtsam_variable_thres").as_int();
        node->declare_parameter("gnss.gtsam_marg_variable_thres", 1); p_nmea->p_assign->marg_thred = node->get_parameter("gnss.gtsam_marg_variable_thres").as_int();
        node->declare_parameter("gnss.outlier_thres", 0.1); p_nmea->p_assign->outlier_thres = node->get_parameter("gnss.outlier_thres").as_double();
        node->declare_parameter("gnss.outlier_thres_init", 0.1); p_nmea->p_assign->outlier_thres_init = node->get_parameter("gnss.outlier_thres_init").as_double();
        node->declare_parameter("gnss.gnss_sample_period", 0.1); p_nmea->nmea_sample_period = node->get_parameter("gnss.gnss_sample_period").as_double();
        node->declare_parameter("nmea.ppp_std_thres", 20.0); p_nmea->p_assign->ppp_std_threshold = node->get_parameter("nmea.ppp_std_thres").as_double();
        node->declare_parameter("gnss.nolidar", false); nolidar = node->get_parameter("gnss.nolidar").as_bool();
        node->declare_parameter("gnss.window_size", 2); p_nmea->wind_size = node->get_parameter("gnss.window_size").as_int();
        p_nmea->p_assign->initNoises();
    }
}

Eigen::Matrix<double, 3, 1> SO3ToEuler(const SO3 &rot) 
{
    double sy = sqrt(rot(0,0)*rot(0,0) + rot(1,0)*rot(1,0));
    bool singular = sy < 1e-6;
    double x, y, z;
    if(!singular)
    {
        x = atan2(rot(2, 1), rot(2, 2));
        y = atan2(-rot(2, 0), sy);   
        z = atan2(rot(1, 0), rot(0, 0));  
    }
    else
    {    
        x = atan2(-rot(1, 2), rot(1, 1));    
        y = atan2(-rot(2, 0), sy);    
        z = 0;
    }
    Eigen::Matrix<double, 3, 1> ang(x, y, z);
    return ang;
}

void open_file()
{
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    if (GNSS_ENABLE)
    {
        fout_rtk.open(DEBUG_FILE_DIR("pos_rtk.txt"),ios::out);
        fout_rtk.setf(ios::fixed, ios::floatfield);
        fout_rtk.precision(6);
        fout_global.open(DEBUG_FILE_DIR("pos_est.txt"),ios::out);
        fout_global.setf(ios::fixed, ios::floatfield);
        fout_global.precision(6);
        fout_ppp.open(DEBUG_FILE_DIR("pos_ppp.txt"),ios::out);
        fout_ppp.setf(ios::fixed, ios::floatfield);
        fout_ppp.precision(6);
    }
    if (fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

}

void cout_state_to_file(Eigen::Vector3d &pos_lla)
{
    {
        Eigen::Vector3d pos_enu, pos_ecef;
        if (!nolidar)
        {
            Eigen::Vector3d pos_r = kf_output.x_.rot * p_gnss->Tex_imu_r + kf_output.x_.pos; // maybe improper.normalized()
            // Eigen::Vector3d truth_imu;
            // truth_imu << 0.0, 0.0, 0.14; // 0.0, 0.02, -0.43; // -0.16126, 0.35852, -0.30799; // deg // 
            // Eigen::Vector3d pos_r = kf_output.x_.rot * truth_imu + kf_output.x_.pos; // maybe improper.normalized()
            Eigen::Matrix3d enu_rot = p_gnss->p_assign->isamCurrentEstimate.at<gtsam::Rot3>(P(0)).matrix();
            Eigen::Vector3d anc_cur = p_gnss->p_assign->isamCurrentEstimate.at<gtsam::Vector3>(E(0));
            pos_enu = p_gnss->local2enu(enu_rot, anc_cur, pos_r);
            pos_ecef = enu_rot * pos_r + anc_cur;
            local_poses.push_back(anc_cur);
            local_rots.push_back(enu_rot);
            pos_lla = ecef2geo(pos_ecef);
        }
        else
        {
            Eigen::Vector3d pos_r = kf_output.x_.rot * p_gnss->Tex_imu_r + kf_output.x_.pos; // .normalized()
            pos_enu = p_gnss->local2enu(Eigen::Matrix3d::Zero(), Eigen::Vector3d::Zero(), pos_r);
            pos_lla = ecef2geo(pos_r);
        }
        // local_poses.push_back(kf_output.x_.pos);
        // local_rots.push_back(kf_output.x_.rot);
        est_poses.push_back(pos_enu);
        time_frame.push_back(time_predict_last_const);
    }
}

void cout_state_to_file_nmea()
{
    {
        Eigen::Vector3d pos_enu;
        if (!nolidar)
        {
            Eigen::Vector3d truth_imu;
            truth_imu << 0.0, 0.0, 0.14; // 0.0, 0.02, -0.43; // 
            // Eigen::Vector3d pos_r = kf_output.x_.rot * p_nmea->Tex_imu_r + kf_output.x_.pos; // maybe improper.normalized()
            Eigen::Vector3d pos_r = kf_output.x_.rot * truth_imu + kf_output.x_.pos; // maybe improper.normalized()
            Eigen::Matrix3d enu_rot = p_nmea->p_assign->isamCurrentEstimate.at<gtsam::Rot3>(P(0)).matrix();
            Eigen::Vector3d anc_cur = p_nmea->p_assign->isamCurrentEstimate.at<gtsam::Vector3>(E(0));
            pos_enu = enu_rot * pos_r + anc_cur;
        }
        else
        {
            pos_enu = kf_output.x_.rot * p_nmea->Tex_imu_r + kf_output.x_.pos; // .normalized()
        }
        local_poses.push_back(kf_output.x_.pos);
        local_rots.push_back(kf_output.x_.rot);
        est_poses.push_back(pos_enu);
        time_frame.push_back(time_predict_last_const);
    }
}

void reset_cov_output(Eigen::Matrix<double, 24, 24> & P_init_output)
{
    P_init_output = MD(24, 24)::Identity() * 0.01;
    P_init_output.block<3, 3>(15, 15) = MD(3,3)::Identity() * 0.0001;
    // P_init_output.block<6, 6>(6, 6) = MD(6,6)::Identity() * 0.0001;
    P_init_output.block<6, 6>(18, 18) = MD(6,6)::Identity() * 0.001;
}
