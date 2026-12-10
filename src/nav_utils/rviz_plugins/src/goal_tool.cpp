/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */
// ROS 2 port and height property: Copyright (c) 2026 Yiliang Zhou.
// Interaction reference: ZJU-FAST-Lab/ego-planner, rviz_plugins/Pose3DTool.
#include <cmath>
#include <memory>
#include <OgreSceneNode.h>
#include <QKeyEvent>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_rendering/objects/arrow.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace rviz {
class Goal3DTool : public rviz_common::Tool {
public:
  Goal3DTool() {
    shortcut_key_ = 'g';
    topic_ = new rviz_common::properties::StringProperty(
        "Topic", "/goal_pose", "Navigation goal topic", getPropertyContainer());
    height_ = new rviz_common::properties::FloatProperty(
        "Height", 0.0, "Absolute goal Z in the RViz Fixed Frame (metres)", getPropertyContainer());
  }

  void onInitialize() override {
    setName("3D Nav Goal");
    node_ = context_->getRosNodeAbstraction().lock()->get_raw_node();
    arrow_ =
        std::make_unique<rviz_rendering::Arrow>(scene_manager_, nullptr, 0.6f, 0.06f, 0.2f, 0.12f);
    arrow_->setColor(0, 1, 0, 1);
    updatePublisher();
    deactivate();
  }

  void activate() override {
    dragging_ = false;
    adjusting_ = false;
    yaw_ = 0;
    updatePublisher();
    setStatus("Left drag: XY/yaw. Hold right while dragging: height. Release left: publish. Esc: "
              "cancel. Height is absolute Fixed Frame Z.");
  }

  void deactivate() override {
    dragging_ = false;
    adjusting_ = false;
    if (arrow_)
      arrow_->getSceneNode()->setVisible(false);
  }

  int processKeyEvent(QKeyEvent *event, rviz_common::RenderPanel *) override {
    if (event->key() == Qt::Key_Escape) {
      deactivate();
      return Finished | Render;
    }
    return 0;
  }

  int processMouseEvent(rviz_common::ViewportMouseEvent &event) override {
    if (event.leftDown()) {
      auto point = projection_.getViewportPointProjectionOnXYPlane(event.panel->getRenderWindow(),
                                                                   event.x, event.y);
      if (!point.first)
        return 0;
      position_ = point.second;
      position_.z = height_->getFloat();
      yaw_ = 0;
      dragging_ = true;
      adjusting_ = false;
      previous_y_ = event.y;
      preview();
      return Render;
    }
    if (dragging_ && event.rightDown()) {
      adjusting_ = true;
      previous_y_ = event.y;
      return Render;
    }
    if (dragging_ && event.type == QEvent::MouseMove && event.left()) {
      if (adjusting_ || event.right()) {
        adjusting_ = true;
        position_.z -= (event.y - previous_y_) / 50.0;
        height_->setFloat(position_.z);
      } else {
        auto point = projection_.getViewportPointProjectionOnXYPlane(event.panel->getRenderWindow(),
                                                                     event.x, event.y);
        if (point.first)
          yaw_ = std::atan2(point.second.y - position_.y, point.second.x - position_.x);
      }
      previous_y_ = event.y;
      preview();
      return Render;
    }
    if (dragging_ && event.leftUp()) {
      geometry_msgs::msg::PoseStamped goal;
      goal.header.frame_id = context_->getFixedFrame().toStdString();
      goal.header.stamp = node_->now();
      goal.pose.position.x = position_.x;
      goal.pose.position.y = position_.y;
      goal.pose.position.z = position_.z;
      goal.pose.orientation.z = std::sin(yaw_ / 2);
      goal.pose.orientation.w = std::cos(yaw_ / 2);
      updatePublisher();
      publisher_->publish(goal);
      deactivate();
      return Finished | Render;
    }
    return 0;
  }

private:
  void updatePublisher() {
    const auto topic = topic_->getStdString();
    if (!publisher_ || topic != published_topic_) {
      publisher_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(topic, 10);
      published_topic_ = topic;
    }
  }

  void preview() {
    arrow_->setPosition(position_);
    arrow_->setOrientation(Ogre::Quaternion(Ogre::Radian(yaw_), Ogre::Vector3::UNIT_Z) *
                           Ogre::Quaternion(Ogre::Degree(-90), Ogre::Vector3::UNIT_Y));
    arrow_->getSceneNode()->setVisible(true);
    setStatus(QString("Goal: x=%1 y=%2 z=%3 m. Release left to publish; Esc cancels.")
                  .arg(position_.x, 0, 'f', 2)
                  .arg(position_.y, 0, 'f', 2)
                  .arg(position_.z, 0, 'f', 2));
  }

  rviz_common::properties::StringProperty *topic_;
  rviz_common::properties::FloatProperty *height_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
  std::string published_topic_;
  std::unique_ptr<rviz_rendering::Arrow> arrow_;
  rviz_rendering::ViewportProjectionFinder projection_;
  Ogre::Vector3 position_;
  bool dragging_ = false, adjusting_ = false;
  int previous_y_ = 0;
  double yaw_ = 0;
};
} // namespace rviz
PLUGINLIB_EXPORT_CLASS(rviz::Goal3DTool, rviz_common::Tool)
