#pragma once

// #include </home/mbr/sensor/livox_driver_ws/devel/include/livox_ros_driver/CustomMsg.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "tools/point_types.h"
#include "common/cloudMap.hpp"

namespace zjloc
{

    /**
     * 预处理雷达点云
     *
     * 将Velodyne, ouster, avia等数据转到FullCloud
     * 该类由MessageSync类持有，负责将收到的雷达消息与IMU同步并预处理后，再交给LO/LIO算法
     */
    class CloudConvert
    {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        enum class LidarType
        {
            AVIA = 1,    // 大疆的固态雷达
            VELO32,      // Velodyne 32线
            OUST64,      // ouster 64线
            UNITREE_L2 = 6,
            ROBOSENSE16 = 4, //  速腾16线
            PANDAR,
        };

        CloudConvert() = default;
        ~CloudConvert() = default;

        /**
         * 处理livox avia 点云
         * @param msg
         * @param pcl_out
         */
        // void Process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, FullCloudPtr &pcl_out);
        void UnitreeL2Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
        void Process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, std::vector<point3D> &pcl_out);

        /**
         * 处理sensor_msgs::msg::PointCloud2点云
         * @param msg
         * @param pcl_out
         */
        void Process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, std::vector<point3D> &pcl_out);
        // void Process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg, FullCloudPtr &pcl_out);

        /// 从YAML中读取参数
        void LoadFromYAML(const std::string &yaml);

        //  返回激光的时间
        double getTimeSpan() { return timespan_; }

        LidarType lidar_type_ = LidarType::AVIA; // 雷达类型

    private:
        void AviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);
        void Oust64Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
        void VelodyneHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
        void RobosenseHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
        void PandarHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
        double calculateAngleBetweenVectors(const Eigen::Vector3d& vec1, const Eigen::Vector3d& vec2);

        // FullPointCloudType cloud_full_, cloud_out_; // 输出点云
        std::vector<point3D> cloud_full_, cloud_out_; //  输出点云

        int point_filter_num_ = 1; // 跳点
        bool notimestamp = false;
        double blind = 0.1;
        bool use_points_with_valid = false;
        bool normal_est = false;
        double timespan_;
    };
} // namespace zjloc