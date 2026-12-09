// c++ lib
#include <cmath>
#include <vector>
#include <mutex>
#include <queue>
#include <thread>
#include <chrono>
#include <functional>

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

#include "tools/io_utils.h"

nav_msgs::msg::Path laserOdoPath;

DEFINE_string(config_yaml, "./config/mapping_go2.yaml", "配置文件");
#define DEBUG_FILE_DIR(name) (std::string(std::string(ROOT_DIR) + "log/" + name))

class main_eskf_rosbag
{

public:
    main_eskf_rosbag(const rclcpp::Node::SharedPtr &node) : nh(node)
    {
        config_file = nh->declare_parameter<std::string>("config_path", "config/mapping_go2.yaml");
        if (std::filesystem::path(config_file).is_relative())
            config_file = ament_index_cpp::get_package_share_directory("ct_lio") + "/" + config_file;
        bag_path_ = nh->declare_parameter<std::string>("bag_path", "");
        if (bag_path_.empty()) throw std::runtime_error("Set ROS parameter bag_path to a rosbag2 directory");
        std::filesystem::create_directories(std::string(ROOT_DIR) + "log");
        std::cout << ANSI_COLOR_GREEN << "config_file:" << config_file << ANSI_COLOR_RESET << std::endl;

        lio = new zjloc::lidarodom();
        if (!lio->init(config_file))
        {
            return;
        }

        pub_scan = nh->create_publisher<sensor_msgs::msg::PointCloud2>("scan", 10);
        auto cloud_pub_func = std::function<bool(std::string & topic_name, zjloc::CloudPtr & cloud, double time)>(
            [&](std::string &topic_name, zjloc::CloudPtr &cloud, double time)
            {
                sensor_msgs::msg::PointCloud2::SharedPtr cloud_ptr_output(new sensor_msgs::msg::PointCloud2());
                pcl::toROSMsg(*cloud, *cloud_ptr_output);

                cloud_ptr_output->header.stamp = ct_lio::stampFromSeconds(time);
                cloud_ptr_output->header.frame_id = "map";
                if (topic_name == "laser")
                    pub_scan->publish(*cloud_ptr_output);
                else
                    ; // publisher_->publish(*cloud_ptr_output);
                return true;
            }

        );

        pubLaserOdometry = nh->create_publisher<nav_msgs::msg::Odometry>("/odom", 100);
        pubLaserOdometryPath = nh->create_publisher<nav_msgs::msg::Path>("/odometry_path", 5);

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

        vel_pub = nh->create_publisher<std_msgs::msg::Float32>("/velocity", 1);
        dist_pub = nh->create_publisher<std_msgs::msg::Float32>("/move_dist", 1);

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

        measurement_process = std::thread(&zjloc::lidarodom::run, lio);
        std::cout << ANSI_COLOR_GREEN_BOLD << "init successful" << ANSI_COLOR_RESET << std::endl;
    }
    void Stop() { lio->stop(); if (measurement_process.joinable()) measurement_process.join(); }
    ~main_eskf_rosbag() { Stop(); delete convert; delete lio; }

    void Run()
    {
        auto yaml = YAML::LoadFile(config_file);
        std::string laser_topic = yaml["common"]["lid_topic"].as<std::string>();
        std::string imu_topic = yaml["common"]["imu_topic"].as<std::string>();

        zjloc::RosbagIO rosbag_io(bag_path_);
        rosbag_io
            .AddPointCloud2Handle(laser_topic,
                                  [&](sensor_msgs::msg::PointCloud2::SharedPtr msg) -> bool
                                  {
                                      std::vector<point3D> cloud_out;
                                      zjloc::common::Timer::Evaluate([&]()
                                                                     { convert->Process(msg, cloud_out); },
                                                                     "laser convert");

                                      zjloc::common::Timer::Evaluate([&]() { // boost::mt19937_64 g;
                                          double sample_size = lio->getIndex() < 20 ? 0.1 : 0.3;
                                          std::mt19937_64 g;
                                          std::shuffle(cloud_out.begin(), cloud_out.end(), g);
                                          subSampleFrame(cloud_out, sample_size);
                                          std::shuffle(cloud_out.begin(), cloud_out.end(), g);
                                      },
                                                                     "laser ds");

                                      lio->pushData(cloud_out, std::make_pair(ct_lio::stampSeconds(msg->header.stamp), convert->getTimeSpan()));
                                      return true;
                                  })
            .AddImuHandle(imu_topic,
                          [&](IMUPtr imu) -> bool
                          {
                              lio->pushData(imu);
                              return true;
                          })
            .Go();
        std::cout << ANSI_COLOR_GREEN_BOLD << "rosbag_io out done. " << ANSI_COLOR_RESET << std::endl;
    }

private:
    zjloc::lidarodom *lio;
    zjloc::CloudConvert *convert;
    std::string config_file = std::string(ROOT_DIR) + "config/mapping_go2.yaml";
    std::string bag_path_;
    rclcpp::Node::SharedPtr nh;
    std::thread measurement_process;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubLaserOdometry;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubLaserOdometryPath;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr vel_pub;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr dist_pub;
};

int main(int argc, char **argv)
{
    google::InitGoogleLogging(argv[0]);
    FLAGS_stderrthreshold = google::INFO;
    FLAGS_colorlogtostderr = true;
    // ROS arguments are parsed by rclcpp, not gflags.

    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("ct_lio_eskf");

    main_eskf_rosbag lio(nh);
    lio.Run();

    rclcpp::spin(nh);
    lio.Stop();

    zjloc::common::Timer::PrintAll();
    zjloc::common::Timer::DumpIntoFile(DEBUG_FILE_DIR("log_time.txt"));

    std::cout << ANSI_COLOR_GREEN_BOLD << " out done. " << ANSI_COLOR_RESET << std::endl;

    rclcpp::shutdown();
    return 0;
}