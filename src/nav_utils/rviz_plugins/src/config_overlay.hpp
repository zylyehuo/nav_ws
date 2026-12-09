// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <string>

// A small Ogre overlay, without adding native windows over RViz's scene.
class ConfigOverlay {
public:
  explicit ConfigOverlay(const rclcpp::Node::SharedPtr &node);
  ~ConfigOverlay();
  void setVisible(bool visible);
  ConfigOverlay(const ConfigOverlay &) = delete;
  ConfigOverlay &operator=(const ConfigOverlay &) = delete;

private:
  std::string name_;
};
