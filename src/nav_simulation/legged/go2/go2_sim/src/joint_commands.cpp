// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
// Explicit conversion avoids the JointState ROS->Gazebo conversion fault in
// the installed Humble bridge. All joint arrays are validated before use.
#include <cmath>
#include <ignition/msgs/model.pb.h>
#include <ignition/msgs/stringmsg.pb.h>
#include <ignition/transport/Node.hh>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("go2_joint_commands");
  ignition::transport::Node transport;
  auto pub = transport.Advertise<ignition::msgs::Model>("/go2/joint_targets");
  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
      "sim/joint_targets", 10, [&](sensor_msgs::msg::JointState::ConstSharedPtr m) {
        if (m->name.size() != 12 || m->position.size() != 12)
          return;
        ignition::msgs::Model msg;
        for (size_t i = 0; i < 12; i++) {
          if (!std::isfinite(m->position[i]))
            return;
          auto *j = msg.add_joint();
          j->set_name(m->name[i]);
          j->mutable_axis1()->set_position(m->position[i]);
        }
        pub.Publish(msg);
      });
  auto mode_pub = transport.Advertise<ignition::msgs::StringMsg>("/go2/control_mode");
  auto mode_sub = node->create_subscription<std_msgs::msg::String>(
      "sim/locomotion_state", 10, [&](std_msgs::msg::String::ConstSharedPtr m) {
        if (m->data != "standing" && m->data != "walking")
          return;
        ignition::msgs::StringMsg msg;
        msg.set_data(m->data);
        mode_pub.Publish(msg);
      });
  rclcpp::spin(node);
  rclcpp::shutdown();
}
