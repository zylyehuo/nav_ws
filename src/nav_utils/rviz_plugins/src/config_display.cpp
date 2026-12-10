// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include "rviz_plugins/config_overlay.hpp"

#include <memory>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>
#include <rviz_rendering/render_system.hpp>

namespace rviz_plugins {
class ConfigurationDisplay : public rviz_common::Display {
public:
  void onInitialize() override {
    const auto abstraction = context_->getRosNodeAbstraction().lock();
    if (!abstraction)
      return;
    const auto node = abstraction->get_raw_node();
    rviz_rendering::RenderSystem::get()->prepareOverlays(context_->getSceneManager());
    overlay_ = std::make_unique<ConfigOverlay>(node);
    overlay_->setVisible(isEnabled());
    auto *description = new rviz_common::properties::StringProperty(
        "说明", "nav_config", "只显示导航可选模块，不查询或依赖定位、建图节点。", this);
    description->setReadOnly(true);
    for (const auto &item :
         {std::make_pair("全局规划器", "global_planner"),
          std::make_pair("局部规划器", "local_planner"), std::make_pair("优化器", "plan_optimizer"),
          std::make_pair("控制器", "controller")}) {
      const auto value =
          node->get_parameter("configuration." + std::string(item.second)).as_string();
      auto *property = new rviz_common::properties::StringProperty(
          item.first, QString::fromStdString(value),
          "读取本次launch实际选择。修改nav_core配置后重新启动生效。", this);
      property->setReadOnly(true);
    }
    setStatus(rviz_common::properties::StatusProperty::Ok, "nav_config", "当前启动配置已加载");
  }

protected:
  void onEnable() override {
    if (overlay_)
      overlay_->setVisible(true);
    context_->queueRender();
  }

  void onDisable() override {
    if (overlay_)
      overlay_->setVisible(false);
    context_->queueRender();
  }

private:
  std::unique_ptr<ConfigOverlay> overlay_;
};
} // namespace rviz_plugins

PLUGINLIB_EXPORT_CLASS(rviz_plugins::ConfigurationDisplay, rviz_common::Display)
