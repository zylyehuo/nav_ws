#include "tools/ros2_time.h"
//
// Created by xiang on 2021/7/20.
//
#include "tools/io_utils.h"

#include <glog/logging.h>

namespace zjloc
{

    void TxtIO::Go()
    {
        if (!fin)
        {
            LOG(ERROR) << "未能找到文件";
            return;
        }

        while (!fin.eof())
        {
            std::string line;
            std::getline(fin, line);
            if (line.empty())
            {
                continue;
            }

            if (line[0] == '#')
            {
                // 以#开头的是注释
                continue;
            }

            // load data from line
            std::stringstream ss;
            ss << line;
            std::string data_type;
            ss >> data_type;

            if (data_type == "IMU" && imu_proc_)
            {
                double time, gx, gy, gz, ax, ay, az;
                ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
                // imu_proc_(IMU(time, Vec3d(gx, gy, gz) * math::kDEG2RAD, Vec3d(ax, ay, az)));
                imu_proc_(IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)));
            }
            else if (data_type == "ODOM" && odom_proc_)
            {
                double time, wl, wr;
                ss >> time >> wl >> wr;
                odom_proc_(Odom(time, wl, wr));
            }
        }

        LOG(INFO) << "done.";
    }

    void RosbagIO::Go()
    {
        rosbag2_cpp::Reader bag;
        bag.open(bag_file_);
        for (const auto &topic : bag.get_all_topics_and_types())
        {
            auto expected = expected_types_.find(topic.name);
            if (expected != expected_types_.end() && expected->second != topic.type)
                throw std::runtime_error("Unexpected message type on " + topic.name + ": " + topic.type);
        }
        LOG(INFO) << "running in " << bag_file_ << ", reg process func: " << process_func_.size();
        while (rclcpp::ok() && bag.has_next() && !global::FLAG_EXIT)
        {
            auto m = bag.read_next();
            auto iter = process_func_.find(m->topic_name);
            if (iter != process_func_.end()) iter->second(m);
        }
        bag.close();

        LOG(INFO) << "bag " << bag_file_ << " finished.";
    }

    RosbagIO &RosbagIO::AddImuHandle(const std::string &topic_name, RosbagIO::ImuHandle f)
    {
        expected_types_[topic_name] = "sensor_msgs/msg/Imu";
        return AddHandle(topic_name, [f](const std::shared_ptr<rosbag2_storage::SerializedBagMessage> &m) -> bool
                         {
            auto msg = Deserialize<sensor_msgs::msg::Imu>(m);
            if (msg == nullptr) {
                return false;
            }

            IMUPtr imu;
            double scale = 1.0;
            // FIXME:  Livox内置imu的加计需要乘上重力常数,scale=9.885 or scale=1.0
            imu =
                std::make_shared<IMU>(ct_lio::stampSeconds(msg->header.stamp),
                                      Vec3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
                                      Vec3d(msg->linear_acceleration.x * scale, msg->linear_acceleration.y * scale,
                                            msg->linear_acceleration.z * scale));

            return f(imu); });
    }

} // namespace zjloc