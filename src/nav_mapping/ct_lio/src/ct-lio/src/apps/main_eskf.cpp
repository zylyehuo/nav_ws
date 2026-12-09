// c++ lib
#include <cmath>
#include <vector>
#include <mutex>
#include <queue>
#include <thread>
#include <chrono>
#include <functional>
#include <pcl/filters/voxel_grid.h>

// ros lib
#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <filesystem>
#include <iomanip>
#include "tools/ros2_time.h"
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <gflags/gflags.h>
#include <glog/logging.h>
#include <yaml-cpp/yaml.h>
#include <random>

#include "common/utility.h"
#include "preprocess/cloud_convert/cloud_convert.h"
#include "liw/lio/lidarodom.h"

nav_msgs::msg::Path laserOdoPath;

zjloc::lidarodom *lio;
zjloc::CloudConvert *convert;

#define DEBUG_FILE_DIR(name) (std::string(std::string(ROOT_DIR) + "log/" + name))

void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
{

    std::vector<point3D> cloud_out;
    zjloc::common::Timer::Evaluate([&]()
                                   { convert->Process(msg, cloud_out); },
                                   "laser convert");

    zjloc::common::Timer::Evaluate([&]()
                                   { 
        double sample_size = lio->getIndex() < 20 ? 0.01 : 0.01;
        // double sample_size = 0.01;
        std::mt19937_64 g;
        std::shuffle(cloud_out.begin(), cloud_out.end(), g);
        subSampleFrame(cloud_out, sample_size);
        std::shuffle(cloud_out.begin(), cloud_out.end(), g); },
                                   "laser ds");

    lio->pushData(cloud_out, std::make_pair(ct_lio::stampSeconds(msg->header.stamp), convert->getTimeSpan()));
}


void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{

    sensor_msgs::msg::PointCloud2::SharedPtr cloud(new sensor_msgs::msg::PointCloud2(*msg));
    static int c = 0;
    // if (c % 2 == 0 && use_velodyne)
    {
        std::vector<point3D> cloud_out;
        zjloc::common::Timer::Evaluate([&]()
                                       { convert->Process(msg, cloud_out); },
                                       "laser convert");

        zjloc::common::Timer::Evaluate([&]() { // boost::mt19937_64 g;
            double sample_size = lio->getIndex() < 20 ? 0.01 : 0.05;
            // double sample_size = 0.05;
            std::mt19937_64 g;
            std::shuffle(cloud_out.begin(), cloud_out.end(), g);
            subSampleFrame(cloud_out, sample_size);
            std::shuffle(cloud_out.begin(), cloud_out.end(), g);
        },
                                       "laser ds");

        // lio->pushData(cloud_out, std::make_pair(ct_lio::stampSeconds(msg->header.stamp) - convert->getTimeSpan(), convert->getTimeSpan())); //  FIXME: for staircase dataset(header timestamp is the frame end)
        lio->pushData(cloud_out, std::make_pair(ct_lio::stampSeconds(msg->header.stamp), convert->getTimeSpan())); //  normal
    }
    c++;
}

void imuHandler(const sensor_msgs::msg::Imu::ConstSharedPtr &msg, double acceleration_scale)
{
    IMUPtr imu = std::make_shared<zjloc::IMU>(
        ct_lio::stampSeconds(msg->header.stamp),
        Vec3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
        acceleration_scale * Vec3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z));
    lio->pushData(imu);
}

void updateStatus(const std_msgs::msg::Int32::ConstSharedPtr &msg)
{
    int type = msg->data;
    if (type == 1)
    {
    }
    else if (type == 2)
    {
    }
    else if (type == 3)
        ;
    else if (type == 4)
        ;
    else
        ;
}
pcl::PointCloud<pcl::PointXYZI>::Ptr pcl_wait_save(new pcl::PointCloud<pcl::PointXYZI>());
int main(int argc, char **argv)
{
    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold = google::INFO;
    FLAGS_colorlogtostderr = true;
    // ROS arguments are parsed by rclcpp, not gflags.

    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("ct_lio_eskf");

    const auto share = ament_index_cpp::get_package_share_directory("ct_lio");
    std::string config_file = nh->declare_parameter<std::string>("config_path", "config/mapping_go2.yaml");
    if (std::filesystem::path(config_file).is_relative())
        config_file = share + "/" + config_file;
    std::filesystem::create_directories(std::string(ROOT_DIR) + "log");

    // std::string config_file = std::string(ROOT_DIR) + "config/mapping_go2.yaml";
    std::cout << ANSI_COLOR_GREEN << "config_file:" << config_file << ANSI_COLOR_RESET << std::endl;

    lio = new zjloc::lidarodom();
    if (!lio->init(config_file))
    {
        return -1;
    }

    const auto map_file = nh->declare_parameter<std::string>("map_path", "scans.pcd");
    const auto map_path = (std::filesystem::path(ROOT_DIR) / "PCD" / map_file).string();
    if (lio->save_pcd) std::filesystem::create_directories(std::filesystem::path(map_path).parent_path());
    if (lio->save_pcd_body) std::filesystem::create_directories(std::string(ROOT_DIR) + "result/pcd");
    if (lio->pose_save_en) std::filesystem::create_directories(std::string(ROOT_DIR) + "result");

    auto yaml = YAML::LoadFile(config_file);
    const double map_save_leaf_size = yaml["odometry"]["map_save_leaf_size"].as<double>(0.0);
    if (!std::isfinite(map_save_leaf_size) || map_save_leaf_size < 0.0)
    {
        RCLCPP_ERROR(nh->get_logger(), "odometry.map_save_leaf_size must be finite and >= 0");
        rclcpp::shutdown();
        return 1;
    }
    auto compact_saved_map = [&]()
    {
        // Only reduce the exported map; registration and published clouds are unchanged.
        if (map_save_leaf_size > 0.0)
        {
            const auto before = pcl_wait_save->size();
            pcl::VoxelGrid<pcl::PointXYZI> filter;
            filter.setInputCloud(pcl_wait_save);
            filter.setLeafSize(map_save_leaf_size, map_save_leaf_size, map_save_leaf_size);
            pcl::PointCloud<pcl::PointXYZI> reduced;
            filter.filter(reduced);
            pcl_wait_save->swap(reduced);
            RCLCPP_INFO(nh->get_logger(), "Map save voxel %.3f m: %zu -> %zu points",
                        map_save_leaf_size, before, pcl_wait_save->size());
        }
    };

    auto pub_scan = nh->create_publisher<sensor_msgs::msg::PointCloud2>("scan", 10);
    auto pub_scan_lidar = nh->create_publisher<sensor_msgs::msg::PointCloud2>("scan_lidar", 10);
    auto cloud_pub_func = std::function<bool(std::string & topic_name, zjloc::CloudPtr & cloud, double time)>(
        [&](std::string &topic_name, zjloc::CloudPtr &cloud, double time)
        {
            sensor_msgs::msg::PointCloud2::SharedPtr cloud_ptr_output(new sensor_msgs::msg::PointCloud2());
            pcl::toROSMsg(*cloud, *cloud_ptr_output);

            cloud_ptr_output->header.stamp = ct_lio::stampFromSeconds(time);
            cloud_ptr_output->header.frame_id = "map";

            if (topic_name == "laser")
            {
                pub_scan->publish(*cloud_ptr_output);
                if (lio->save_pcd)
                {
                    int size = cloud->points.size(); // 修改后的代码
                    zjloc::CloudPtr laserCloudWorld(new zjloc::PointCloudType(size, 1));
                    for (int i = 0; i < size; i++)
                    {
                        laserCloudWorld->points[i] = cloud->points[i]; // 直接复制点云数据
                    }
                    *pcl_wait_save += *laserCloudWorld;

                }
            }
            if (topic_name == "laser_scan")
            { // 发布和保存雷达坐标系下的点云
                pub_scan_lidar->publish(*cloud_ptr_output);
                if (lio->save_pcd_body)
                {
                    // subSampleFrame(points, 0.075);
                    std::string all_points_dir(std::string(std::string(ROOT_DIR) + "result/pcd/") + std::to_string(lio->getIndex() - 1) + std::string(".pcd"));
                    pcl::PCDWriter pcd_writer;
                    std::cout << "current scan saved to " << all_points_dir << std::endl;
                    std::cout << "cloud size is : " << cloud->points.size() << std::endl;
                    // 添加对于当前点云的点云数量为零的情况之下进行保存判断
                    if (cloud->points.size() > 0)
                    {
                        pcd_writer.writeBinary(all_points_dir, *cloud);
                    }
                }
                // std::cout << "index_frame " << lio->getIndex() << std::endl;
                // if (lio->save_pcd_body)
                // {
                //     std::string all_points_dir(std::string(std::string(ROOT_DIR) + "result/pcd/") + std::to_string(time) + std::string(".pcd"));
                //     pcl::PCDWriter pcd_writer;
                //     std::cout << "current scan saved to " << all_points_dir << std::endl;
                //     pcd_writer.writeBinary(all_points_dir, *cloud);
                // }
            }; // publisher_->publish(*cloud_ptr_output);
            return true;
        }

    );

    auto pubLaserOdometry = nh->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    auto pubLaserOdometryPath = nh->create_publisher<nav_msgs::msg::Path>("/odometry_path", 5);

    auto pose_pub_func = std::function<bool(std::string & topic_name, SE3 & pose, double stamp)>(
        [&](std::string &topic_name, SE3 &pose, double stamp)
        {
            static tf2_ros::TransformBroadcaster br(nh);
            geometry_msgs::msg::TransformStamped transform;
            Eigen::Quaterniond q_current(pose.so3().matrix());
            transform.transform.translation.x = pose.translation().x();
            transform.transform.translation.y = pose.translation().y();
            transform.transform.translation.z = pose.translation().z();
            transform.transform.rotation.x = q_current.x();
            transform.transform.rotation.y = q_current.y();
            transform.transform.rotation.z = q_current.z();
            transform.transform.rotation.w = q_current.w();
            if (topic_name == "laser")
            {
                transform.header.stamp = ct_lio::stampFromSeconds(stamp);
                transform.header.frame_id = "map";
                transform.child_frame_id = "base_link";
                br.sendTransform(transform);

                // publish odometry
                nav_msgs::msg::Odometry laserOdometry;
                laserOdometry.header.frame_id = "map";
                laserOdometry.child_frame_id = "base_link";
                laserOdometry.header.stamp = ct_lio::stampFromSeconds(stamp);

                laserOdometry.pose.pose.orientation.x = q_current.x();
                laserOdometry.pose.pose.orientation.y = q_current.y();
                laserOdometry.pose.pose.orientation.z = q_current.z();
                laserOdometry.pose.pose.orientation.w = q_current.w();
                laserOdometry.pose.pose.position.x = pose.translation().x();
                laserOdometry.pose.pose.position.y = pose.translation().y();
                laserOdometry.pose.pose.position.z = pose.translation().z();
                pubLaserOdometry->publish(laserOdometry);
                if (lio->pose_save_en)
                {
                    // if(lio->getIndex() == 0)
                    // {
                    //     std::ofstream foutC(std::string(std::string(std::string(ROOT_DIR) + "result/poses.txt")), std::ios::out);
                    //     foutC.close();
                    // }

                    std::ofstream foutC(std::string(std::string(std::string(ROOT_DIR) + "result/poses.json")), std::ios::app);
                    foutC.setf(std::ios::fixed, std::ios::floatfield); // wxyz(hba) or xyzw(lmmaping) and stamp
                    foutC.precision(6);
                    // foutC << stamp << " ";
                    foutC.precision(5);
                    // foutC << laserOdometry.pose.pose.position.x << " "
                    //         << laserOdometry.pose.pose.position.y << " "
                    //         << laserOdometry.pose.pose.position.z << " "
                    //         << laserOdometry.pose.pose.orientation.w << " "
                    //         << laserOdometry.pose.pose.orientation.x << " "
                    //         << laserOdometry.pose.pose.orientation.y << " "
                    //         << laserOdometry.pose.pose.orientation.z << std::endl;
                    foutC << laserOdometry.header.stamp.sec << "."
                          << std::setw(9) << std::setfill('0') << laserOdometry.header.stamp.nanosec << std::setfill(' ') << " "
                          << laserOdometry.pose.pose.position.x << " "
                          << laserOdometry.pose.pose.position.y << " "
                          << laserOdometry.pose.pose.position.z << " "
                          << laserOdometry.pose.pose.orientation.w << " "
                          << laserOdometry.pose.pose.orientation.x << " "
                          << laserOdometry.pose.pose.orientation.y << " "
                          << laserOdometry.pose.pose.orientation.z << std::endl;

                    // 额外保存一个不带 timestamp 的版本
                    std::ofstream foutNoStamp(std::string(std::string(ROOT_DIR) + "result/poses_no_stamp.json"), std::ios::app);
                    foutNoStamp.setf(std::ios::fixed, std::ios::floatfield);
                    foutNoStamp.precision(5);
                    foutNoStamp << laserOdometry.pose.pose.position.x << " "
                                << laserOdometry.pose.pose.position.y << " "
                                << laserOdometry.pose.pose.position.z << " "
                                << laserOdometry.pose.pose.orientation.w << " "
                                << laserOdometry.pose.pose.orientation.x << " "
                                << laserOdometry.pose.pose.orientation.y << " "
                                << laserOdometry.pose.pose.orientation.z << std::endl;
                }

                //  publish path
                geometry_msgs::msg::PoseStamped laserPose;
                laserPose.header = laserOdometry.header;
                laserPose.pose = laserOdometry.pose.pose;
                laserOdoPath.header.stamp = laserOdometry.header.stamp;
                laserOdoPath.poses.push_back(laserPose);
                laserOdoPath.header.frame_id = "map";
                pubLaserOdometryPath->publish(laserOdoPath);
            }

            return true;
        }

    );

    auto vel_pub = nh->create_publisher<std_msgs::msg::Float32>("/velocity", 1);
    auto dist_pub = nh->create_publisher<std_msgs::msg::Float32>("/move_dist", 1);

    auto data_pub_func = std::function<bool(std::string & topic_name, double time1, double time2)>(
        [&](std::string &topic_name, double time1, double time2)
        {
            std_msgs::msg::Float32 time_rviz;

            time_rviz.data = time1;
            if (topic_name == "velocity")
                vel_pub->publish(time_rviz);
            else
                dist_pub->publish(time_rviz);

            return true;
        }

    );

    lio->setFunc(cloud_pub_func);
    lio->setFunc(pose_pub_func);
    lio->setFunc(data_pub_func);

    convert = new zjloc::CloudConvert;
    convert->LoadFromYAML(config_file);
    std::cout << ANSI_COLOR_GREEN_BOLD << "init successful" << ANSI_COLOR_RESET << std::endl;

    std::string laser_topic = yaml["common"]["lid_topic"].as<std::string>();
    std::string imu_topic = yaml["common"]["imu_topic"].as<std::string>();

    // A single executor serializes sensor callbacks.
    rclcpp::SubscriptionBase::SharedPtr subLaserCloud;
    if (convert->lidar_type_ == zjloc::CloudConvert::LidarType::AVIA)
    {
        subLaserCloud = nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            laser_topic, rclcpp::SensorDataQoS().keep_last(100), livox_pcl_cbk);
    }
    else
        subLaserCloud = nh->create_subscription<sensor_msgs::msg::PointCloud2>(
            laser_topic, rclcpp::SensorDataQoS().keep_last(100), standard_pcl_cbk);
    const double acceleration_scale = yaml["common"]["imu_acc_scale"].as<double>(1.0);
    auto sub_imu_ori = nh->create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, rclcpp::SensorDataQoS().keep_last(500),
        [acceleration_scale](sensor_msgs::msg::Imu::ConstSharedPtr msg) { imuHandler(msg, acceleration_scale); });
    auto sub_type = nh->create_subscription<std_msgs::msg::Int32>("/change_status", 2, updateStatus);

    std::thread measurement_process(&zjloc::lidarodom::run, lio);

    rclcpp::spin(nh);
    lio->stop();
    measurement_process.join();

    zjloc::common::Timer::PrintAll();
    zjloc::common::Timer::DumpIntoFile(DEBUG_FILE_DIR("log_time.txt"));

    std::cout << ANSI_COLOR_GREEN_BOLD << " out done. " << ANSI_COLOR_RESET << std::endl;
    if (!pcl_wait_save->empty())
    {
        compact_saved_map();
        pcl::PCDWriter pcd_writer;
        if (pcd_writer.writeBinary(map_path, *pcl_wait_save) == 0)
            cout << "Current scan saved to " << map_path << endl;
        else
            std::cerr << "Failed to save current scan to " << map_path << endl;
        pcl_wait_save->clear(); // 确保在每次保存后清空等待保存的点云，防止重复保存
    }
    else
    {
        cout << "No data to save." << endl;
    }

    rclcpp::shutdown();
    return 0;
}