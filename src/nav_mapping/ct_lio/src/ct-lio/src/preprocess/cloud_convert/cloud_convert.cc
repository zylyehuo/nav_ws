#include "unitree_l2_cloud.hpp"
#include <algorithm>
#include <stdexcept>
#include "tools/ros2_time.h"
#include "cloud_convert.h"

#include <glog/logging.h>
#include <yaml-cpp/yaml.h>
// #include <execution>

// Robosense drivers may publish FLOAT32 or UINT8 intensity.
namespace robosense_ros
{
    struct EIGEN_ALIGN16 PointFloat
    {
        PCL_ADD_POINT4D;
        float intensity = 0;
        uint16_t ring = 0;
        double timestamp = 0;
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
}
POINT_CLOUD_REGISTER_POINT_STRUCT(robosense_ros::PointFloat,
    (float, x, x)(float, y, y)(float, z, z)(float, intensity, intensity)
    (uint16_t, ring, ring)(double, timestamp, timestamp))

namespace zjloc
{

    void CloudConvert::Process(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg, std::vector<point3D> &pcl_out)
    {
        AviaHandler(msg);
        pcl_out = cloud_out_;
    }


    void CloudConvert::Process(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg,
                               std::vector<point3D> &pcl_out)
    {
        switch (lidar_type_)
        {
        case LidarType::UNITREE_L2:
            UnitreeL2Handler(msg);
            break;
        case LidarType::OUST64:
            Oust64Handler(msg);
            break;

        case LidarType::VELO32:
            VelodyneHandler(msg);
            break;

        case LidarType::ROBOSENSE16:
            RobosenseHandler(msg);
            break;

        case LidarType::PANDAR:
            PandarHandler(msg);
            break;

        default:
            LOG(ERROR) << "Error LiDAR Type: " << int(lidar_type_);
            break;
        }
        pcl_out = cloud_out_;
    }

    void CloudConvert::AviaHandler(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg)
    {
        cloud_out_.clear();
        cloud_full_.clear();
        int plsize = msg->point_num;
        cloud_out_.reserve(plsize);

        static double tm_scale = 1e9;

        double headertime = ct_lio::stampSeconds(msg->header.stamp);
        timespan_ = msg->points.back().offset_time / tm_scale;

        // std::cout << "span:" << timespan_ << ",0: " << msg->points[0].offset_time / tm_scale
        //           << " , 100: " << msg->points[100].offset_time / tm_scale << std::endl;

        for (int i = 0; i < plsize; i++)
        {
            if (!(std::isfinite(msg->points[i].x) &&
                  std::isfinite(msg->points[i].y) &&
                  std::isfinite(msg->points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = msg->points[i].x * msg->points[i].x + msg->points[i].y * msg->points[i].y +
                           msg->points[i].z * msg->points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            if (/*(msg->points[i].line < N_SCANS) &&*/ ((msg->points[i].tag & 0x30) == 0x10 || (msg->points[i].tag & 0x30) == 0x00))
            {
                point3D point_temp;
                point_temp.raw_point = Eigen::Vector3d(msg->points[i].x, msg->points[i].y, msg->points[i].z);
                point_temp.point = point_temp.raw_point;
                point_temp.relative_time = msg->points[i].offset_time / tm_scale; // curvature unit: ms
                point_temp.intensity = msg->points[i].reflectivity;

                point_temp.timestamp = headertime + point_temp.relative_time;
                point_temp.alpha_time = point_temp.relative_time / timespan_;
                point_temp.timespan = timespan_;
                point_temp.ring = msg->points[i].line;

                cloud_out_.push_back(point_temp);
            }
        }
    }


    void CloudConvert::Oust64Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        cloud_out_.clear();
        cloud_full_.clear();
        pcl::PointCloud<ouster_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.size();
        cloud_out_.reserve(plsize);

        static double tm_scale = 1e9;

        double headertime = ct_lio::stampSeconds(msg->header.stamp);
        timespan_ = pl_orig.points.back().t / tm_scale;
        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].t / tm_scale
        //           << " , 100: " << pl_orig.points[100].t / tm_scale
        //           << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].t / tm_scale; // curvature unit: ms
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;
            point_temp.alpha_time = point_temp.relative_time / timespan_;
            point_temp.timespan = timespan_;
            point_temp.ring = pl_orig.points[i].ring;

            cloud_out_.push_back(point_temp);
        }
    }

    void CloudConvert::RobosenseHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        cloud_out_.clear();
        cloud_full_.clear();
        pcl::PointCloud<robosense_ros::PointFloat> pl_orig;
        const auto field = std::find_if(msg->fields.begin(), msg->fields.end(),
            [](const auto &f) { return f.name == "intensity"; });
        if (field != msg->fields.end() && field->datatype == sensor_msgs::msg::PointField::UINT8)
        {
            pcl::PointCloud<robosense_ros::Point> legacy;
            pcl::fromROSMsg(*msg, legacy);
            pl_orig.resize(legacy.size());
            for (size_t i = 0; i < legacy.size(); ++i)
            {
                const auto &src = legacy[i];
                auto &dst = pl_orig[i];
                dst.x = src.x; dst.y = src.y; dst.z = src.z;
                dst.intensity = src.intensity;
                dst.ring = src.ring; dst.timestamp = src.timestamp;
            }
        }
        else
        {
            pcl::fromROSMsg(*msg, pl_orig);
        }
        int plsize = pl_orig.size();
        cloud_out_.reserve(plsize);

        double headertime = ct_lio::stampSeconds(msg->header.stamp);
        if (notimestamp)
        {
            // 没有时间戳就用点在几何上的绕z轴的角度，计算点的时间戳。点云最好不要有遮挡，有遮挡又没有时间戳的数据集你录制的人是不是傻逼，还发你妈的论文
            // 计算点云的在二维平面的投影，找到旋转角度最大的角度。根据差值计算每个点时间戳
            std::vector<std::pair<double, int>> angles; // 记录角度和索引
            double theta_max = -M_PI, theta_min = M_PI;

            // 计算绕Z轴角度
            for (int i = 0; i < plsize; i++)
            {
                if (!(std::isfinite(pl_orig.points[i].x) && std::isfinite(pl_orig.points[i].y)))
                {
                    continue; // 跳过无效点
                }
                double theta = atan2(pl_orig.points[i].y, pl_orig.points[i].x);
                angles.emplace_back(theta, i);

                theta_max = std::max(theta_max, theta);
                theta_min = std::min(theta_min, theta);
            }

            double T_scan = 0.1; // 假设单圈扫描时间 (可调)
            double theta_range = theta_max - theta_min;
            std::cout << "theta_range: " << theta_range << std::endl;
            std::cout << "theta_max: " << theta_max << std::endl;
            std::cout << "theta_min: " << theta_min << std::endl;

            for (auto &[theta, idx] : angles)
            {
                robosense_ros::PointFloat &p = pl_orig.points[idx];

                // 归一化角度并计算时间戳
                // double alpha = (theta - theta_min) / theta_range;
                double alpha = (theta - theta_min) / theta_range;
                // p.timestamp = headertime + alpha * T_scan;
                p.timestamp = alpha * T_scan;
            }
        }
        //  FIXME:  时间戳大于0.1
        auto time_list_robosense = [&](robosense_ros::PointFloat &point_1, robosense_ros::PointFloat &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_robosense);
        while (pl_orig.points[plsize - 1].timestamp - pl_orig.points[0].timestamp >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }

        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;

        // std::cout << timespan_ << std::endl;

        // std::cout << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp << ", "
        //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points[0].timestamp << ", "
        //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points.back().timestamp << std::endl;

        for (int i = 0; i < pl_orig.points.size(); i++)
        {
            if (i % point_filter_num_ != 0)
                continue;
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            // point_temp.timestamp = headertime + point_temp.relative_time;
            point_temp.timestamp = pl_orig.points[i].timestamp;
            point_temp.alpha_time = point_temp.relative_time / timespan_;
            point_temp.timespan = timespan_;
            point_temp.ring = pl_orig.points[i].ring;
            if (point_temp.alpha_time > 1 || point_temp.alpha_time < 0)
                std::cout << point_temp.alpha_time << ", this may error." << std::endl;

            cloud_out_.push_back(point_temp);
        }
    }

    void CloudConvert::VelodyneHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        cloud_out_.clear();
        cloud_full_.clear();

        pcl::PointCloud<velodyne_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.points.size();
        cloud_out_.reserve(plsize);

        double headertime = ct_lio::stampSeconds(msg->header.stamp);

        if (notimestamp)
        {
            // 创建新点云，存储筛选后的点
            // 计算绕Z轴角度
            std::vector<std::pair<double, int>> angles; // 记录角度和索引
            double theta_max = -M_PI, theta_min = M_PI;

            for (int i = 0; i < plsize; i++)
            {
                if (!(std::isfinite(pl_orig.points[i].x) && std::isfinite(pl_orig.points[i].y)))
                {
                    continue; // 跳过无效点
                }

                // double theta = atan2(pl_orig.points[i].y, pl_orig.points[i].x);
                double yaw_angle = atan2(pl_orig.points[i].y, pl_orig.points[i].x) * 57.2957;

                yaw_angle = -yaw_angle;
                angles.emplace_back(yaw_angle, i);
                theta_max = std::max(theta_max, yaw_angle);
                theta_min = std::min(theta_min, yaw_angle);
            }

            double T_scan = 0.1; // 假设单圈扫描时间 (可调)
            double theta_range = theta_max - theta_min;
            std::cout << "theta_range: " << theta_range << std::endl;
            std::cout << "theta_max: " << theta_max << std::endl;
            std::cout << "theta_min: " << theta_min << std::endl;

            for (size_t i = 0; i < angles.size(); i++)
            {
                auto &[theta, idx] = angles[i];
                velodyne_ros::Point &p = pl_orig.points[idx];
                // double alpha = (theta - theta_min) / theta_max;
                double alpha = (theta - theta_min) / theta_range;
                alpha = alpha - alpha * 0.5; // small problem velodyne
                if (alpha < 0)
                {
                    alpha += 1;
                }
                p.time = alpha * T_scan;
                // 输出第一个点、中间的点、最后一个点
                if (i == 0 || i == angles.size() / 2 || i == angles.size() - 1)
                {
                    std::cout << "Index: " << i << ", Point index: " << idx
                              << ", Theta: " << theta
                              << ", Time: " << p.time << std::endl;
                }
            }
        }

        static double tm_scale = 1; //   1e6 - nclt kaist or 1

        //  FIXME:  nclt 及kaist时间戳大于0.1
        auto time_list_velodyne = [&](velodyne_ros::Point &point_1, velodyne_ros::Point &point_2)
        {
            return (point_1.time < point_2.time);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_velodyne);
        while (pl_orig.points[plsize - 1].time / tm_scale >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }
        timespan_ = pl_orig.points.back().time / tm_scale;
        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[0].time / tm_scale << " , 100: " << pl_orig.points[100].time / tm_scale << std::endl;

        for (int i = 0; i < plsize; i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].time / tm_scale; // curvature unit: s
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;
            point_temp.alpha_time = point_temp.relative_time / timespan_;
            point_temp.timespan = timespan_;
            point_temp.ring = pl_orig.points[i].ring;

            cloud_out_.push_back(point_temp);
        }
    }
    void CloudConvert::PandarHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    {
        cloud_out_.clear();
        cloud_full_.clear();

        pcl::PointCloud<pandar_ros::Point> pl_orig;
        pcl::fromROSMsg(*msg, pl_orig);
        int plsize = pl_orig.points.size();
        cloud_out_.reserve(plsize);

        double headertime = ct_lio::stampSeconds(msg->header.stamp);

        static double tm_scale = 1; //   1e6

        auto time_list_pandar = [&](pandar_ros::Point &point_1, pandar_ros::Point &point_2)
        {
            return (point_1.timestamp < point_2.timestamp);
        };
        sort(pl_orig.points.begin(), pl_orig.points.end(), time_list_pandar);
        while (pl_orig.points[plsize - 1].timestamp - pl_orig.points[0].timestamp >= 0.1)
        {
            plsize--;
            pl_orig.points.pop_back();
        }
        timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;

        // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp
        //           << " , 100: " << pl_orig.points[100].timestamp - pl_orig.points[0].timestamp
        //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points[0].timestamp << ", "
        //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points.back().timestamp << std::endl;

        for (int i = 0; i < plsize; i++)
        {
            if (!(std::isfinite(pl_orig.points[i].x) &&
                  std::isfinite(pl_orig.points[i].y) &&
                  std::isfinite(pl_orig.points[i].z)))
                continue;

            if (i % point_filter_num_ != 0)
                continue;

            double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
                           pl_orig.points[i].z * pl_orig.points[i].z;
            if (range > 150 * 150 || range < blind * blind)
                continue;

            point3D point_temp;
            point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
            point_temp.point = point_temp.raw_point;
            point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp;
            point_temp.intensity = pl_orig.points[i].intensity;

            point_temp.timestamp = headertime + point_temp.relative_time;
            point_temp.alpha_time = point_temp.relative_time / timespan_;
            point_temp.timespan = timespan_;
            point_temp.ring = pl_orig.points[i].ring;

            cloud_out_.push_back(point_temp);
        }
    }
    // void CloudConvert::PandarHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
    // {
    //     cloud_out_.clear();
    //     cloud_full_.clear();
    //     // pcl::PointCloud<pandar_ros::Point> pl_orig;
    //     pcl::PointCloud<normal_points_ros::Point> pl_orig;
    //     pcl::fromROSMsg(*msg, pl_orig);
    //     double headertime = ct_lio::stampSeconds(msg->header.stamp);
    //     static double tm_scale = 1; //   1e6

    //     if (use_points_with_valid)
    //     {
    //         // 使用 std::partition 过滤掉 point.valid = 0 的点，将 valid = 1 的点移到前面
    //         auto new_end = std::partition(pl_orig.points.begin(), pl_orig.points.end(),
    //                                       [](const normal_points_ros::Point &pt)
    //                                       { return pt.valid > 0 && pt.timestamp > 0; });
    //         pl_orig.points.erase(new_end, pl_orig.points.end());
    //         // 对过滤后的点按 timestamp 排序
    //         std::sort(pl_orig.points.begin(), pl_orig.points.end(),
    //                   [](const normal_points_ros::Point &point_1, const normal_points_ros::Point &point_2)
    //                   {
    //                       return point_1.timestamp < point_2.timestamp;
    //                   });
    //     }
    //     else
    //     {
    //         std::sort(pl_orig.points.begin(), pl_orig.points.end(),
    //                   [](const normal_points_ros::Point &point_1, const normal_points_ros::Point &point_2)
    //                   {
    //                       return point_1.timestamp < point_2.timestamp;
    //                   });
    //     }
    //     int plsize = pl_orig.points.size(); // 更新 plsize
    //     // while (pl_orig.points[plsize - 1].timestamp / tm_scale >= 0.1)
    //     // {
    //     //     plsize--;
    //     //     pl_orig.points.pop_back();
    //     // }
    //     cloud_out_.reserve(plsize);
    //     timespan_ = pl_orig.points.back().timestamp - pl_orig.points[0].timestamp;
    //     // std::cout << "span:" << timespan_ << ",0: " << pl_orig.points[1].timestamp - pl_orig.points[0].timestamp
    //     //           << " , 100: " << pl_orig.points[100].timestamp - pl_orig.points[0].timestamp
    //     //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points[0].timestamp << ", "
    //     //           << ct_lio::stampSeconds(msg->header.stamp) - pl_orig.points.back().timestamp << std::endl;

    //     for (int i = 0; i < plsize; i++)
    //     {
    //         if (!(std::isfinite(pl_orig.points[i].x) &&
    //               std::isfinite(pl_orig.points[i].y) &&
    //               std::isfinite(pl_orig.points[i].z)))
    //             continue;

    //         if (i % point_filter_num_ != 0)
    //             continue;

    //         double range = pl_orig.points[i].x * pl_orig.points[i].x + pl_orig.points[i].y * pl_orig.points[i].y +
    //                        pl_orig.points[i].z * pl_orig.points[i].z;

    //         // zhangyuxuan 修改 原版本为if (range > 10 * 10 || range < blind * blind)
    //         // if (range > 150 * 150 || range < blind * blind || pl_orig.points[i].intensity < 3)
    //         if (range > 150 * 150 || range < blind * blind)
    //             continue;
    //         if (pl_orig.points[i].x < -0.1 && abs(pl_orig.points[i].y) < 1 && abs(pl_orig.points[i].z) < 1)
    //         {
    //             continue;
    //         }

    //         point3D point_temp;
    //         point_temp.raw_point = Eigen::Vector3d(pl_orig.points[i].x, pl_orig.points[i].y, pl_orig.points[i].z);
    //         point_temp.point = point_temp.raw_point;
    //         point_temp.relative_time = pl_orig.points[i].timestamp - pl_orig.points[0].timestamp;
    //         point_temp.intensity = pl_orig.points[i].intensity;

    //         point_temp.timestamp = headertime + point_temp.relative_time;
    //         point_temp.alpha_time = point_temp.relative_time / timespan_;
    //         point_temp.timespan = timespan_;
    //         point_temp.ring = pl_orig.points[i].ring;
    //         point_temp.surful_normal = Eigen::Vector3d(pl_orig.points[i].normal_x, pl_orig.points[i].normal_y, pl_orig.points[i].normal_z);
    //         if (normal_est)
    //         {
    //             double dot_product = point_temp.raw_point.dot(point_temp.surful_normal);
    //             if (dot_product > 0)
    //             {
    //                 point_temp.surful_normal = -point_temp.surful_normal.normalized();
    //             }
    //         }

    //         cloud_out_.push_back(point_temp);
    //         // std::cout<<"pl_orig.points[i].timestamp "<<pl_orig.points[i].timestamp<<std::endl;
    //     }
    // }
    double CloudConvert::calculateAngleBetweenVectors(const Eigen::Vector3d &vec1, const Eigen::Vector3d &vec2)
    {
        double cos_theta = vec1.dot(vec2) / (vec1.norm() * vec2.norm());
        cos_theta = std::max(-1.0, std::min(1.0, cos_theta));
        double angle_deg = std::acos(cos_theta) * 180.0 / M_PI;
        return angle_deg; // 返回弧度
    }
    void CloudConvert::LoadFromYAML(const std::string &yaml_file)
    {
        auto yaml = YAML::LoadFile(yaml_file);
        int lidar_type = yaml["preprocess"]["lidar_type"].as<int>();

        point_filter_num_ = yaml["preprocess"]["point_filter_num"].as<int>();
        if (point_filter_num_ < 1)
            throw std::invalid_argument("preprocess.point_filter_num must be >= 1");
        notimestamp = yaml["preprocess"]["notimestamp"].as<bool>();
        blind = yaml["preprocess"]["blind"].as<double>();
        use_points_with_valid = yaml["preprocess"]["use_points_with_valid"].as<bool>();
        normal_est = yaml["preprocess"]["normal_est"].as<bool>();

        if (lidar_type == 1)
        {
            lidar_type_ = LidarType::AVIA;
            LOG(INFO) << "Using AVIA Lidar";
        }
        else if (lidar_type == 2)
        {
            lidar_type_ = LidarType::VELO32;
            LOG(INFO) << "Using Velodyne 32 Lidar";
        }
        else if (lidar_type == 3)
        {
            lidar_type_ = LidarType::OUST64;
            LOG(INFO) << "Using OUST 64 Lidar";
        }
        else if (lidar_type == 4)
        {
            lidar_type_ = LidarType::ROBOSENSE16;
            LOG(INFO) << "Using Robosense 16 LIdar";
        }
        else if (lidar_type == 5)
        {
            lidar_type_ = LidarType::PANDAR;
            LOG(INFO) << "Using Pandar LIdar";
        }
        else if (lidar_type == 6) {
            lidar_type_ = LidarType::UNITREE_L2;
            LOG(INFO) << "Using Unitree L2 Lidar";
        }
        else
        {
            LOG(WARNING) << "unknown lidar_type";
        }
    }

    void CloudConvert::UnitreeL2Handler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
        cloud_out_.clear(); cloud_full_.clear();
        std::vector<unitree_l2::Point> points; std::string error;
        if (!unitree_l2::read(*msg,points,error)) { LOG(ERROR) << error; return; }
        if (points.empty()) return;
        const double start=ct_lio::stampSeconds(msg->header.stamp);
        timespan_=points.back().time;
        for(size_t i=0;i<points.size();i+=std::max(1,point_filter_num_)) {
            const auto &p=points[i];
            if(p.x*p.x+p.y*p.y+p.z*p.z<blind*blind) continue;
            point3D out;
            out.raw_point=Eigen::Vector3d(p.x,p.y,p.z);out.point=out.raw_point;
            out.relative_time=p.time;out.timestamp=start+p.time;
            out.alpha_time=timespan_>0?p.time/timespan_:1.0;
            out.timespan=timespan_;out.ring=p.ring;out.intensity=p.intensity;
            cloud_out_.push_back(out);
        }
    }

} // namespace zjloc

// rostopic echo /nv_liom/normal_vector_cloud --noarr
