/*
 * BSD 3-Clause License - LIGO ROS2 Migration Helper
 * This file contains ROS2 node wrapper and helper functions
 */

#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include "parameters.h"

// Global ROS2 node pointer for callbacks
extern rclcpp::Node::SharedPtr g_node;

// Publisher types
using PointCloud2Pub = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
using OdometryPub = rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr;
using PathPub = rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr;

// Subscriber callback types
using PointCloud2Sub = rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr;
using ImuSub = rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr;
using CustomMsgSub = rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr;

// Helper function to convert time
inline rclcpp::Time double_to_ros_time(double time_sec) {
    return rclcpp::Time(static_cast<int64_t>(time_sec * 1e9));
}

inline double ros_time_to_double(const builtin_interfaces::msg::Time& stamp) {
    return rclcpp::Time(stamp).seconds();
}
