#include "unitree_l2_cloud.hpp"

#include "ros/ROSWrapper.h"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include <algorithm>
#include <stdexcept>
#include <pcl/filters/voxel_grid.h>


using namespace BASIC;

namespace LI2Sup{

void LoadParamFromRos(rclcpp::Node& node)
{
  node.declare_parameter<bool>("lio.map.save_map", false);
  node.get_parameter("lio.map.save_map", g_save_map);

  LOG(INFO) << GREEN << " ---> [Param] map/save_map: "
            << (g_save_map ? "true" : "false") << RESET;

  node.declare_parameter<bool>("lio.eva.timer", false);
  node.get_parameter("lio.eva.timer", g_time_eva);

  node.declare_parameter<bool>("lio.map.if_filter", false);
  node.get_parameter("lio.map.if_filter", g_if_filter);

  node.declare_parameter<std::string>("lio.map.save_map_dir", "");
  node.get_parameter("lio.map.save_map_dir", g_save_map_dir);
  if (g_save_map_dir.empty() || g_save_map_dir.front() != '/')
    g_save_map_dir = g_root_dir + g_save_map_dir;

  node.declare_parameter<std::string>("lio.map.map_name", "default");
  node.get_parameter("lio.map.map_name", g_map_name);

  node.declare_parameter<double>("lio.map.ds_size", 0.5);
  node.get_parameter("lio.map.ds_size", g_map_ds_size);

  node.declare_parameter<int>("lio.map.save_interval", 1);
  node.get_parameter("lio.map.save_interval", g_pcd_save_interval);

  node.declare_parameter<std::string>("lio.ros.lidar_topic", "/lidar");
  node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

  node.declare_parameter<std::string>("lio.ros.imu_topic", "/imu");
  node.get_parameter("lio.ros.imu_topic", g_imu_topic);

  node.declare_parameter<int>("lio.sensor.lidar_type", 0);
  node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

  double temp_range_dis;
  node.declare_parameter<double>("lio.sensor.blind", 0.0);
  node.get_parameter("lio.sensor.blind", temp_range_dis);
  g_blind2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<double>("lio.sensor.maxrange", 100.0);
  node.get_parameter("lio.sensor.maxrange", temp_range_dis);
  g_maxrange2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<int>("lio.sensor.filter_rate", 1);
  node.get_parameter("lio.sensor.filter_rate", g_filter_rate);

  node.declare_parameter<bool>("lio.sensor.enable_downsample", false);
  node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

  node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.2);
  node.get_parameter("lio.sensor.voxel_fliter_size", g_voxel_fliter_size);

  node.declare_parameter<double>("lio.sensor.gravity_norm", 9.81);
  node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

  node.declare_parameter<int>("lio.sensor.imu_type", 0);
  node.get_parameter("lio.sensor.imu_type", g_imu_type);

  node.declare_parameter<double>("lio.sensor.imu_na", 0.0);
  node.get_parameter("lio.sensor.imu_na", g_imu_na);

  node.declare_parameter<double>("lio.sensor.imu_ng", 0.0);
  node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

  node.declare_parameter<double>("lio.sensor.imu_nba", 0.0);
  node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

  node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0);
  node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

  // ================= extrinsic =================
  std::vector<double> extrinsic_lidar_imu;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.lidar_imu", std::vector<double>(12, 0.0));
  node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);

  V3 __t(extrinsic_lidar_imu[0],
         extrinsic_lidar_imu[1],
         extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) {
    r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  }
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);

  std::vector<double> extrinsic_odom_robo;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);

  __t = V3(extrinsic_odom_robo[0],
           extrinsic_odom_robo[1],
           extrinsic_odom_robo[2]);

  auto temp_R =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0,
                          Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0,
                          Eigen::Vector3d::UnitX());

  g_odom_robo.R_ = temp_R.cast<scalar>();
  g_odom_robo.R_ = g_odom_robo.R_.transpose().eval();
  g_odom_robo = SE3(g_odom_robo.R_, __t);

  auto temp_R_yaw =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                        Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

  // ================= hash map =================
  node.declare_parameter<int>("lio.hash_map.hash_capacity", 1000000);
  node.get_parameter("lio.hash_map.hash_capacity", g_ivox_capacity);

  node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
  node.get_parameter("lio.hash_map.vox_resolution", g_ivox_resolution);

  // kf
  node.declare_parameter<int>("lio.kf.kf_type", 0);
  node.get_parameter("lio.kf.kf_type", g_kf_type);

  node.declare_parameter<int>("lio.kf.kf_max_iterations", 0);
  node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

  node.declare_parameter<bool>("lio.kf.kf_align_gravity", false);
  node.get_parameter("lio.kf.kf_align_gravity", g_kf_align_gravity);

  node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.0);
  node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

  // submaps
  node.declare_parameter<double>("lio.submap.submap_resolution", 0.0);
  node.get_parameter("lio.submap.submap_resolution", g_submap_resolution);

  node.declare_parameter<int>("lio.submap.submap_capacity", 0);
  node.get_parameter("lio.submap.submap_capacity", g_submap_capacity);

  // visual
  node.declare_parameter<bool>("lio.output.robot", false);
  node.get_parameter("lio.output.robot", g_2_robot);

  node.declare_parameter<bool>("lio.output.planner", false);
  node.get_parameter("lio.output.planner", g_planner_enable);

  node.declare_parameter<bool>("lio.output.plan_env_world", false);
  node.get_parameter("lio.output.plan_env_world", g_2_plan_env_world);

  node.declare_parameter<bool>("lio.output.plan_env_body", false);
  node.get_parameter("lio.output.plan_env_body", g_2_plan_env_body);

  node.declare_parameter<bool>("lio.output.ml_map", false);
  node.get_parameter("lio.output.ml_map", g_2_ml_map);

  node.declare_parameter<bool>("lio.output.map", false);
  node.get_parameter("lio.output.map", g_visual_map);

  node.declare_parameter<bool>("lio.output.dense", false);
  node.get_parameter("lio.output.dense", g_visual_dense);

  node.declare_parameter<int>("lio.output.pub_step", 1);
  node.get_parameter("lio.output.pub_step", g_pub_step);
  if (g_pub_step <= 0) {
    LOG(WARNING) << YELLOW
                 << " ---> [Param] lio.output.pub_step <= 0, force to 1."
                 << RESET;
    g_pub_step = 1;
  }

  node.declare_parameter<bool>("lio.output.tf_from_imu", true);
  node.get_parameter("lio.output.tf_from_imu", g_tf_from_imu);

  node.declare_parameter<double>("lio.output.tf_rate", 50.0);
  node.get_parameter("lio.output.tf_rate", g_tf_rate);
  if (g_tf_rate < 1.0) g_tf_rate = 1.0;

  // ================= relocation =================
  node.declare_parameter<bool>("lio.relocation.update_map", false);
  node.get_parameter("lio.relocation.update_map", g_update_map);

  // 地图加载随机保留比例 (0,1]，1.0 = 全图。注意 YAML 里必须写成小数（如 1.0、0.1），
  // 否则会被解析为 integer 与 double 声明冲突而启动报错。
  node.declare_parameter<double>("lio.relocation.keep_ratio", 1.0);
  node.get_parameter("lio.relocation.keep_ratio", g_reloc_keep_ratio);

  node.declare_parameter<bool>("lio.relocation.local_refine", true);
  node.get_parameter("lio.relocation.local_refine", g_reloc_local_refine);

  node.declare_parameter<bool>("lio.relocation.use_ndt", false);
  node.get_parameter("lio.relocation.use_ndt", g_reloc_use_ndt);

  node.declare_parameter<bool>("lio.relocation.use_icp", true);
  node.get_parameter("lio.relocation.use_icp", g_reloc_use_icp);

  node.declare_parameter<bool>("lio.relocation.pub_debug_cloud", true);
  node.get_parameter("lio.relocation.pub_debug_cloud", g_reloc_pub_debug_cloud);

  node.declare_parameter<int>("lio.relocation.init_frames", 1);
  node.get_parameter("lio.relocation.init_frames", g_reloc_init_frames);
  g_reloc_init_frames = std::max(1, g_reloc_init_frames);

  node.declare_parameter<int>("lio.relocation.imu_init_samples", 20);
  node.get_parameter("lio.relocation.imu_init_samples", g_reloc_imu_init_samples);
  g_reloc_imu_init_samples = std::max(1, g_reloc_imu_init_samples);

  node.declare_parameter<int>("lio.relocation.icp_max_iterations", 8);
  node.get_parameter("lio.relocation.icp_max_iterations", g_reloc_icp_max_iterations);
  g_reloc_icp_max_iterations = std::max(1, g_reloc_icp_max_iterations);

  node.declare_parameter<int>("lio.relocation.ndt_max_iterations", 6);
  node.get_parameter("lio.relocation.ndt_max_iterations", g_reloc_ndt_max_iterations);
  g_reloc_ndt_max_iterations = std::max(1, g_reloc_ndt_max_iterations);

  node.declare_parameter<int>("lio.relocation.update_map_delay_frames", 100);
  node.get_parameter("lio.relocation.update_map_delay_frames", g_reloc_update_map_delay_frames);
  g_reloc_update_map_delay_frames = std::max(0, g_reloc_update_map_delay_frames);

  node.declare_parameter<int>("lio.relocation.update_map_step", 3);
  node.get_parameter("lio.relocation.update_map_step", g_reloc_update_map_step);
  g_reloc_update_map_step = std::max(1, g_reloc_update_map_step);

  node.declare_parameter<double>("lio.relocation.local_radius", 8.0);
  node.get_parameter("lio.relocation.local_radius", g_reloc_local_radius);

  node.declare_parameter<double>("lio.relocation.local_z_radius", 2.5);
  node.get_parameter("lio.relocation.local_z_radius", g_reloc_local_z_radius);

  node.declare_parameter<double>("lio.relocation.source_voxel", 0.5);
  node.get_parameter("lio.relocation.source_voxel", g_reloc_source_voxel);

  node.declare_parameter<double>("lio.relocation.target_voxel", 0.6);
  node.get_parameter("lio.relocation.target_voxel", g_reloc_target_voxel);

  node.declare_parameter<int>("lio.relocation.min_target_points", 300);
  node.get_parameter("lio.relocation.min_target_points", g_reloc_min_target_points);

  node.declare_parameter<int>("lio.relocation.max_target_points", 30000);
  node.get_parameter("lio.relocation.max_target_points", g_reloc_max_target_points);

  node.declare_parameter<double>("lio.relocation.max_corr_dist", 1.2);
  node.get_parameter("lio.relocation.max_corr_dist", g_reloc_max_corr_dist);

  node.declare_parameter<double>("lio.relocation.fitness_thresh", 1.0);
  node.get_parameter("lio.relocation.fitness_thresh", g_reloc_fitness_thresh);

  node.declare_parameter<double>("lio.relocation.max_time_ms", 500.0);
  node.get_parameter("lio.relocation.max_time_ms", g_reloc_max_time_ms);

  node.declare_parameter<double>("lio.relocation.ndt_resolution", 1.0);
  node.get_parameter("lio.relocation.ndt_resolution", g_reloc_ndt_resolution);

  std::vector<double> init_pose;
  node.declare_parameter<std::vector<double>>(
      "lio.relocation.init_pose", std::vector<double>(6, 0.0));
  node.get_parameter("lio.relocation.init_pose", init_pose);

  g_init_px    = init_pose[0];
  g_init_py    = init_pose[1];
  g_init_pz    = init_pose[2];
  g_init_roll  = init_pose[3];
  g_init_pitch = init_pose[4];
  g_init_yaw   = init_pose[5];

  LOG(INFO) << GREEN << " ---> [Params]: Load from ROS2 parameter server."
            << RESET;
}


void livox2pcl(const livox_ros_driver2::msg::CustomMsg::SharedPtr& msg, CloudPtr& point_cloud){
  point_cloud->clear();
  CloudPtr cloud_full(new PointCloudType());
  int plsize = msg->point_num;
  cloud_full->resize(plsize);
  point_cloud->reserve(plsize);
  std::vector<bool> is_valid_pt(plsize, false);
  std::vector<std::size_t> index(plsize - 1);
  std::iota(std::begin(index), std::end(index), 1);

  std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const uint &i) {
    if((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00)
    {
      // if (i % g_filter_rate == 0) 
      {
        cloud_full->at(i).x = msg->points[i].x;
        cloud_full->at(i).y = msg->points[i].y;
        cloud_full->at(i).z = msg->points[i].z;
        cloud_full->at(i).intensity = msg->points[i].reflectivity;

        if ((abs(cloud_full->at(i).x - cloud_full->at(i - 1).x) > 1e-7) ||
            (abs(cloud_full->at(i).y - cloud_full->at(i - 1).y) > 1e-7) ||
            (abs(cloud_full->at(i).z - cloud_full->at(i - 1).z) > 1e-7))
        {
          double normal_dis = cloud_full->at(i).x * cloud_full->at(i).x + 
                              cloud_full->at(i).y * cloud_full->at(i).y +
                              cloud_full->at(i).z * cloud_full->at(i).z;
          if(normal_dis > g_blind2 and normal_dis < g_maxrange2){
            is_valid_pt[i] = true;
          }
        }
      }
    }
  });

  for (int i = 1; i < plsize; i++) {
    if (is_valid_pt[i]) {
      point_cloud->points.push_back(cloud_full->at(i));
    }
  }
}


std::string lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size())) return "UNKNOWN";
  return LID_TYPE_NAMES[type];
}


inline bool validPoint(double x, double y, double z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return false;

  double d2 = x * x + y * y + z * z;
  return (d2 > g_blind2 && d2 < g_maxrange2);
}


inline double stampToSec(const builtin_interfaces::msg::Time& t)
{
  return static_cast<double>(t.sec) +
         static_cast<double>(t.nanosec) * 1e-9;
}


inline builtin_interfaces::msg::Time toRosTime(double t_sec)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(std::floor(t_sec));
  t.nanosec = static_cast<uint32_t>((t_sec - t.sec) * 1e9);
  return t;
}


ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options)
: rclcpp::Node("super_lio", options)
{
  LoadParamFromRos(*this);
  global_frame_=declare_parameter<std::string>("lio.ros.global_frame","map");
  imu_frame_=declare_parameter<std::string>("lio.ros.imu_frame","imu");
  global_map_visualization_leaf_=declare_parameter<double>("lio.visual.global_map_voxel_size",0.0);
  if (!std::isfinite(global_map_visualization_leaf_) || global_map_visualization_leaf_<0.0)
    throw std::invalid_argument("lio.visual.global_map_voxel_size must be finite and nonnegative");
  LOG(INFO) << GREEN << " ---> Using Lidar type: "
            << lidarTypeToString(g_lidar_type) << RESET;

  msg2uav_.header.frame_id = global_frame_;
  path_.header.frame_id = global_frame_;

  setupIO();
}


void ROSWrapper::setupIO(){
  //// input ======================================
  cb_sensor_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sub_opt;
  sub_opt.callback_group = cb_sensor_;

  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(500))
                 .best_effort()
                 .durability_volatile();

  auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(20)).durability_volatile();
  const auto lidar_reliability = declare_parameter<std::string>(
      "lio.ros.lidar_reliability", "best_effort");
  if (lidar_reliability == "reliable") lidar_qos.reliable();
  else if (lidar_reliability == "best_effort") lidar_qos.best_effort();
  else throw std::invalid_argument("lio.ros.lidar_reliability must be reliable or best_effort");
  RCLCPP_INFO(get_logger(), "LiDAR subscription reliability: %s", lidar_reliability.c_str());

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      g_imu_topic,
      imu_qos,
      std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sub_opt);

  if (g_lidar_type == LID_TYPE::LIVOX) {
    sub_lidar_ =
        this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            g_lidar_topic,
            lidar_qos,
            std::bind(&ROSWrapper::livoxHandler, this, std::placeholders::_1),
            sub_opt);
  } else {
    sub_lidar_std_ =
        this->create_subscription<sensor_msgs::msg::PointCloud2>(
            g_lidar_topic,
            lidar_qos,
            std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
            sub_opt);
  }

  /// output ======================================
  const auto odometry_source = declare_parameter<std::string>("lio.ros.odometry_source", "lidar");
  if (odometry_source != "lidar" && odometry_source != "imu")
    throw std::invalid_argument("lio.ros.odometry_source must be lidar or imu");
  primary_odom_from_imu_ = odometry_source == "imu";
  RCLCPP_INFO(get_logger(), "Primary odometry source: %s; cloud odometry remains LiDAR-synchronized",
              odometry_source.c_str());
  pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/odom", 100);
  pub_cloud_odom_ = this->create_publisher<nav_msgs::msg::Odometry>("/lio/cloud_odom", 10);

  pub_imu_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/imu/odom", 10);

  pub_robo_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/robo/odom", 10);

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
      "/lio/path", 10);

  pub_cloud_world_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_world", 10);

  tf_broadcaster_ =
      std::make_shared<tf2_ros::TransformBroadcaster>(this);
}


void ROSWrapper::repropagate_imu(){
  // The optimizer resets prediction to the cloud timestamp. Replay every
  // buffered later sample, rather than integrating the full delay using only
  // the newest measurement. Called in the shared sensor callback group.
  DynamicState imu_state, robot_state;
  for (const auto& imu : imu_buffer_) {
    if (imu.secs > eskf_->GetTime()) eskf_->Predict(imu, imu_state, robot_state);
  }
}

void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  IMUData data;
  data.secs = stampToSec(msg->header.stamp);
  data.acc  = V3(msg->linear_acceleration.x,
                 msg->linear_acceleration.y,
                 msg->linear_acceleration.z);
  data.gyr  = V3(msg->angular_velocity.x,
                 msg->angular_velocity.y,
                 msg->angular_velocity.z);

  // ROS IMU covariance is in the same sensor axes as the measurement.
  // Zero/negative/invalid covariance means unavailable: retain YAML fallback.
  auto read_covariance = [](const std::array<double,9>& values, BASIC::M3& out) {
    Eigen::Matrix3d covariance;
    for(int row=0;row<3;++row) for(int col=0;col<3;++col)
      covariance(row,col)=values[3*row+col];
    if (!covariance.allFinite() || (covariance.diagonal().array()<=0).any() ||
        !covariance.isApprox(covariance.transpose(),1e-9)) return false;
    Eigen::LLT<Eigen::Matrix3d> factor(covariance);
    if (factor.info()!=Eigen::Success) return false;
    out=covariance.cast<BASIC::scalar>();
    return true;
  };
  data.has_acc_cov=read_covariance(msg->linear_acceleration_covariance,data.acc_cov);
  data.has_gyr_cov=read_covariance(msg->angular_velocity_covariance,data.gyr_cov);

  if (last_timestamp_imu_ >= 0.0 && data.secs-last_timestamp_imu_ > 0.05) {
    RCLCPP_WARN(get_logger(), "IMU receive gap: previous=%.9f current=%.9f gap=%.6fs",
                last_timestamp_imu_, data.secs, data.secs-last_timestamp_imu_);
  }
  if (data.secs < last_timestamp_imu_) {
    LOG(WARNING) << "imu loop back, clear buffer";
    imu_buffer_.clear();
    imu_buffer_.push_back(data);
    last_timestamp_imu_ = data.secs;
    // eskf_->Reset();   // todo:
    return;
  }

  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;

  DynamicState imu_state, robo_state;
  if(eskf_->Predict(data, imu_state, robo_state) && pose_ready_.load()){
    // Use the same output frame for predicted odometry, optimized odometry,
    // registered clouds and TF. Body-frame angular velocity is unchanged.
    imu_state.p = output_rotation_ * imu_state.p;
    imu_state.v = output_rotation_ * imu_state.v;
    imu_state.R = output_rotation_ * imu_state.R;
    robo_state.p = output_rotation_ * robo_state.p;
    robo_state.R = output_rotation_ * robo_state.R;
    nav_msgs::msg::Odometry odom_imu, odom_robo;

    {
      odom_imu.pose.pose.position.x = imu_state.p(0);
      odom_imu.pose.pose.position.y = imu_state.p(1);
      odom_imu.pose.pose.position.z = imu_state.p(2);

      Quat q(imu_state.R);
      q.normalize();

      odom_imu.pose.pose.orientation.x = q.x();
      odom_imu.pose.pose.orientation.y = q.y();
      odom_imu.pose.pose.orientation.z = q.z();
      odom_imu.pose.pose.orientation.w = q.w();

      // Odometry twist is expressed in child_frame_id (IMU), not world axes.
      const V3 velocity_imu = imu_state.R.transpose() * imu_state.v;
      odom_imu.twist.twist.linear.x = velocity_imu(0);
      odom_imu.twist.twist.linear.y = velocity_imu(1);
      odom_imu.twist.twist.linear.z = velocity_imu(2);

      odom_imu.twist.twist.angular.x = imu_state.w(0);
      odom_imu.twist.twist.angular.y = imu_state.w(1);
      odom_imu.twist.twist.angular.z = imu_state.w(2);
    }

    {
      odom_robo.pose.pose.position.x = robo_state.p(0);
      odom_robo.pose.pose.position.y = robo_state.p(1);
      odom_robo.pose.pose.position.z = robo_state.p(2);

      Quat q(robo_state.R);
      q.normalize();

      odom_robo.pose.pose.orientation.x = q.x();
      odom_robo.pose.pose.orientation.y = q.y();
      odom_robo.pose.pose.orientation.z = q.z();
      odom_robo.pose.pose.orientation.w = q.w();
    }

    odom_imu.header.stamp = msg->header.stamp;
    odom_robo.header.stamp = msg->header.stamp;
    odom_imu.header.frame_id = global_frame_;
    odom_imu.child_frame_id = imu_frame_;
    odom_robo.header.frame_id = global_frame_;
    pub_imu_odom_->publish(odom_imu);
    if (primary_odom_from_imu_)
      pub_odom_->publish(odom_imu);
    pub_robo_odom_->publish(odom_robo);

    // 高频 TF 从 IMU predict 链路发布；这样 /tf 不再被 LiDAR 帧率、ICP/NDT、点云发布、iVox 插入拖慢。
    if (g_tf_from_imu) {
      static double last_tf_pub_time = -1.0e18;
      const double min_tf_dt = 1.0 / std::max(1.0, g_tf_rate);
      if (data.secs - last_tf_pub_time >= min_tf_dt) {
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = msg->header.stamp;
        tf_msg.header.frame_id = global_frame_;
        tf_msg.child_frame_id = imu_frame_;
        tf_msg.transform.translation.x = imu_state.p(0);
        tf_msg.transform.translation.y = imu_state.p(1);
        tf_msg.transform.translation.z = imu_state.p(2);

        Quat q_tf(imu_state.R);
        q_tf.normalize();
        tf_msg.transform.rotation.x = q_tf.x();
        tf_msg.transform.rotation.y = q_tf.y();
        tf_msg.transform.rotation.z = q_tf.z();
        tf_msg.transform.rotation.w = q_tf.w();
        tf_broadcaster_->sendTransform(tf_msg);
        last_tf_pub_time = data.secs;
      }
    }
  }
}


void ROSWrapper::livoxHandler(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg){
  if(msg->point_num < 10) return;
  LidarData lidar_data;
  std::size_t ptsize = msg->point_num;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());
  lidar_data.pc->reserve(ptsize / g_filter_rate + 1);

  double offset_time = 0.0;
  for(std::size_t _i = 0; _i < ptsize; _i += g_filter_rate){
    auto& pt = msg->points[_i];
    auto tag = pt.tag & 0x30;
    if (tag == 0x10 || tag == 0x00){
      auto dis = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if(dis > g_blind2 && dis < g_maxrange2){
        offset_time = pt.offset_time * 1e-9;
        lidar_data.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset_time);
      }
    }
  }
  lidar_data.start_time = stampToSec(msg->header.stamp);
  lidar_data.end_time   = lidar_data.start_time + offset_time;
  lidar_buffer_.push_back(lidar_data);
}


void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  if(msg->data.size() < 10) return;
  const double received_stamp = stampToSec(msg->header.stamp);
  if (last_received_cloud_stamp_ >= 0.0 && received_stamp-last_received_cloud_stamp_ > 0.15) {
    RCLCPP_WARN(get_logger(), "LiDAR receive gap: previous=%.9f current=%.9f gap=%.6fs queued=%zu age=%.6fs",
                last_received_cloud_stamp_, received_stamp,
                received_stamp-last_received_cloud_stamp_, lidar_buffer_.size(),
                now().seconds()-received_stamp);
  }
  last_received_cloud_stamp_ = received_stamp;
  
  LidarData lidar_data;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

  double offset_time = 0.0;
  double dis = 0.0;

  switch (g_lidar_type) {

  case LID_TYPE::UNITREE_L2:
  {
    std::vector<unitree_l2::Point> points; std::string error;
    if (!unitree_l2::read(*msg, points, error)) { std::cerr << error << std::endl; return; }
    lidar_data.start_time = stampToSec(msg->header.stamp);
    for (size_t i=0;i<points.size();i+=std::max(1,g_filter_rate)) {
      const auto &p=points[i];
      if (!validPoint(p.x,p.y,p.z)) continue;
      lidar_data.pc->emplace_back(p.x,p.y,p.z,p.intensity,p.time);
    }
    if (lidar_data.pc->empty()) return;
    lidar_data.end_time=lidar_data.start_time+lidar_data.pc->points.back().offset_time;
    break;
  }
  case LID_TYPE::HESAI16:
  {
    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    const double time_begin = pl_orig.points[0].timestamp;
    lidar_data.start_time = time_begin;
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
    {
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.timestamp - time_begin;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = time_begin + offset_time;
    break;
  }
  case LID_TYPE::VEL_NCLT:
  {
    pcl::PointCloud<NCLT::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);
    
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.time * 1e-6;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, 1.0, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }
  case LID_TYPE::VELO16:
  case LID_TYPE::VELO32:
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, pt.time);
    }
    lidar_data.end_time = lidar_data.start_time + lidar_data.pc->points.back().offset_time;
    break;
  }
  case OUSTER:
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = stampToSec(msg->header.stamp);

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.t * 1e-9;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + offset_time;
    break;
  }

  case RSLIDAR:
  {
    pcl::PointCloud<rslidar_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    if (pl_orig.empty()) return;

    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);

    // rslidar_sdk 的 timestamp 是 double，通常是每个点的绝对时间戳。
    // 为了让后端去畸变使用 offset_time，这里统一转成相对本帧起点的时间。
    const double time_begin = pl_orig.points.front().timestamp;
    lidar_data.start_time = time_begin;

    for (std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate) {
      const auto& pt = pl_orig.points[i];

      if (!validPoint(pt.x, pt.y, pt.z)) continue;

      offset_time = pt.timestamp - time_begin;

      // 保险：如果某些包里的 timestamp 不是绝对时间，而已经是相对时间，
      // 那么 time_begin 可能接近 0；这里不要额外乘 1e-9。
      if (offset_time < 0.0) continue;

      lidar_data.pc->emplace_back(
          pt.x,
          pt.y,
          pt.z,
          static_cast<float>(pt.intensity),
          offset_time);
    }

    if (lidar_data.pc->empty()) return;

    lidar_data.end_time = lidar_data.start_time + lidar_data.pc->points.back().offset_time;
    break;
  }
  default:
    return;
  }
  
  lidar_buffer_.push_back(lidar_data);
}


bool ROSWrapper::sync_measure(MeasureGroup& meas){
  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }

  if(last_timestamp_lidar_ > meas.lidar.end_time){
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }

  if (last_timestamp_imu_ < meas.lidar.end_time) {
    return false;
  }

  meas.imu.clear();
  while (!imu_buffer_.empty() && imu_buffer_.front().secs <= meas.lidar.end_time) {
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }
  // Propagate exactly to the lidar observation time. Dropping the fractional
  // IMU interval here makes UpdateObserve advance last_obs_time_ beyond the
  // state actually propagated, losing that interval on every scan.
  if (!meas.imu.empty() && meas.imu.back().secs < meas.lidar.end_time &&
      !imu_buffer_.empty()) {
    const auto &left = meas.imu.back();
    const auto &right = imu_buffer_.front();
    const double alpha = (meas.lidar.end_time-left.secs)/(right.secs-left.secs);
    IMUData boundary = left;
    boundary.secs = meas.lidar.end_time;
    boundary.acc = left.acc + alpha*(right.acc-left.acc);
    boundary.gyr = left.gyr + alpha*(right.gyr-left.gyr);
    boundary.has_acc_cov=left.has_acc_cov && right.has_acc_cov;
    boundary.has_gyr_cov=left.has_gyr_cov && right.has_gyr_cov;
    boundary.acc_cov=(1-alpha)*(1-alpha)*left.acc_cov+alpha*alpha*right.acc_cov;
    boundary.gyr_cov=(1-alpha)*(1-alpha)*left.gyr_cov+alpha*alpha*right.gyr_cov;
    meas.imu.push_back(boundary);
  }
  // Retain the boundary as the left interpolation sample for the next scan.
  // ESKF ignores samples at/before last_obs_time_, so it is not integrated twice.
  if (!meas.imu.empty()) imu_buffer_.push_front(meas.imu.back());

  last_timestamp_lidar_ = meas.lidar.end_time;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}


void ROSWrapper::pub_odom(const NavState& state){
  if (!pose_ready_.load()) return;
  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = global_frame_;
  odom.child_frame_id = imu_frame_;

  odom.header.stamp = toRosTime(state.timestamp);
  odom.pose.pose.position.x = state.p[0];
  odom.pose.pose.position.y = state.p[1];
  odom.pose.pose.position.z = state.p[2];

  V4 temp_q = state.R.coeffs();
  odom.pose.pose.orientation.x = temp_q[0];
  odom.pose.pose.orientation.y = temp_q[1];
  odom.pose.pose.orientation.z = temp_q[2];
  odom.pose.pose.orientation.w = temp_q[3];

  // Keep estimator velocity in world axes internally; standardize only at publication.
  const V3 velocity_imu = state.R.R_.transpose() * state.v;
  odom.twist.twist.linear.x = velocity_imu[0];
  odom.twist.twist.linear.y = velocity_imu[1];
  odom.twist.twist.linear.z = velocity_imu[2];

  if (!primary_odom_from_imu_)
    pub_odom_->publish(odom); // Original LiDAR-rate output for non-Go2 profiles.
  pub_cloud_odom_->publish(odom); // same optimized state as the registered cloud

  V3 robo_position = state.R.R_ * ( - g_odom_robo.R_ * g_odom_robo.t_) + state.p;

  if(g_2_robot){
    static auto pub_msg2uav_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose", 10);
    M3 robo_rotation = state.R.R_ * g_odom_robo.R_;
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.pose.position.x = robo_position[0];
    msg2uav_.pose.position.y = robo_position[1];
    msg2uav_.pose.position.z = robo_position[2];
    Quat robo_quat(robo_rotation);
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if((last_path_point_ - robo_position).norm() > 0.1)
  {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_->publish(path_);
    last_path_point_ = robo_position;
  }

  if (!g_tf_from_imu) {
    geometry_msgs::msg::TransformStamped tf_msg;

    tf_msg.header.stamp = odom.header.stamp;
    tf_msg.header.frame_id = global_frame_;
    tf_msg.child_frame_id = imu_frame_;

    tf_msg.transform.translation.x = state.p[0];
    tf_msg.transform.translation.y = state.p[1];
    tf_msg.transform.translation.z = state.p[2];

    tf_msg.transform.rotation.x = temp_q.x();
    tf_msg.transform.rotation.y = temp_q.y();
    tf_msg.transform.rotation.z = temp_q.z();
    tf_msg.transform.rotation.w = temp_q.w();

    tf_broadcaster_->sendTransform(tf_msg);
  }

  // tf_msg.child_frame_id = "god";
  // tf_msg.transform.rotation.x = 0.0;
  // tf_msg.transform.rotation.y = 0.0;
  // tf_msg.transform.rotation.z = 0.0;
  // tf_msg.transform.rotation.w = 1.0;
  // tf_broadcaster_->sendTransform(tf_msg);

}


void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time){
  if (!pose_ready_.load()) return;
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = global_frame_;
  cloud.header.stamp = toRosTime(time);
  pub_cloud_world_->publish(cloud);
}


void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time){
  static auto pub_cloud2robot_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/robo/cloud_world", 10);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = global_frame_;
  cloud.header.stamp = toRosTime(time);
  pub_cloud2robot_->publish(cloud);
}


void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, 
  const NavState& state)
{
  static auto pub_cloud_body_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/body/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp); 
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_cloud_body_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, 
   const NavState& state)
{
  static auto pub_cloud_world_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/map/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);  
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];
  pub_cloud_world_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_processing_time(double time, 
  double current_time, double mean_time, double std_time)
{
  static auto pub_processing_time_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lio/processing_time", 10);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = toRosTime(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_processing_time_->publish(msg);
}


void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map){
  // The estimator retains the full input map. This copy is visualization only.
  if (global_map_visualization_leaf_ > 0.0) {
    typename BASIC::CloudPtr::element_type display_map;
    pcl::VoxelGrid<typename BASIC::CloudPtr::element_type::PointType> filter;
    filter.setInputCloud(global_map);
    const float leaf=static_cast<float>(global_map_visualization_leaf_);
    filter.setLeafSize(leaf,leaf,leaf);
    filter.filter(display_map);
    pcl::toROSMsg(display_map,global_map_msg_);
  } else {
    pcl::toROSMsg(*global_map,global_map_msg_);
  }
  global_map_msg_.header.frame_id=global_frame_;
  global_map_msg_.header.stamp=now();
  if (!pub_global_map_) {
    pub_global_map_=create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/global_map",rclcpp::QoS(1).reliable().transient_local());
  }
  // A static map is sent once per update; late subscribers receive the cached map.
  pub_global_map_->publish(global_map_msg_);
  RCLCPP_INFO(get_logger(),"Global map visualization: %zu -> %u points; published latched",
              global_map->size(),global_map_msg_.width*global_map_msg_.height);
}


void ROSWrapper::set_initial_data(BASIC::SE3& init_pose, bool& flg_get_init_guess, bool flg_finish_init)
{
  static auto init_pose_sub =
    this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 1,
        [this, &init_pose, &flg_get_init_guess](
          const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) 
        {
          V3 init_translation;
          init_translation << msg->pose.pose.position.x,
                              msg->pose.pose.position.y,
                              msg->pose.pose.position.z;

          double x = msg->pose.pose.orientation.x;
          double y = msg->pose.pose.orientation.y;
          double z = msg->pose.pose.orientation.z;
          double w = msg->pose.pose.orientation.w;

          Quat init_rotation(w, x, y, z);

          init_pose = BASIC::SE3(SO3(init_rotation.toRotationMatrix()), init_translation);

          flg_get_init_guess = true;

          LOG(INFO) << YELLOW
                  << " ---> GET Initial guess: "
                  << init_translation.transpose()
                  << " yaw: "
                  << init_rotation.toRotationMatrix()
                          .eulerAngles(0, 1, 2)
                          .transpose()
                  << RESET;
        });

  if (flg_finish_init) {
    init_pose_sub.reset();
  }
}


} // namespace END.
