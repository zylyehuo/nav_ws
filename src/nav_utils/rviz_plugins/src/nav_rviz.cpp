/*
 * Copyright (c) 2011, Willow Garage, Inc.
 * Copyright (c) 2017, Open Source Robotics Foundation, Inc.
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

#include <memory>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <QApplication> // NOLINT: cpplint is unable to handle the include order here

#include "rclcpp/rclcpp.hpp"
#include "rviz_common/logging.hpp"
#include "rviz_common/ros_integration/ros_client_abstraction.hpp"
#include "rviz_common/visualizer_app.hpp"
#include "rviz_rendering/render_system.hpp"
#include "rviz_common/visualization_frame.hpp"
#include "rviz_common/visualization_manager.hpp"
#include "rviz_common/display_group.hpp"

int main(int argc, char **argv) {
  // Process only these viewer options; preserve all normal RViz/ROS arguments.
  bool software = true;
  bool show_robot_model = false;
  bool show_tf = false;
  std::vector<char *> args;
  args.push_back(argv[0]);
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--gpu-rendering") == 0) {
      software = false;
    } else if (std::strcmp(argv[i], "--cpu-rendering") == 0) {
      software = true;
    } else if (std::strcmp(argv[i], "--show-robot-model") == 0) {
      show_robot_model = true;
    } else if (std::strcmp(argv[i], "--hide-robot-model") == 0) {
      show_robot_model = false;
    } else if (std::strcmp(argv[i], "--show-tf") == 0) {
      show_tf = true;
    } else if (std::strcmp(argv[i], "--hide-tf") == 0) {
      show_tf = false;
    } else {
      args.push_back(argv[i]);
    }
  }
  argc = static_cast<int>(args.size());
  args.push_back(nullptr);
  argv = args.data();
  if (software) {
    setenv("__GLX_VENDOR_LIBRARY_NAME", "mesa", 1);
    setenv("LIBGL_ALWAYS_SOFTWARE", "1", 1);
    setenv("GALLIUM_DRIVER", "llvmpipe", 1);
    setenv("LP_NUM_THREADS", "4", 1);
  } else {
    // Let the platform's normal hardware driver choose its GPU.
    for (const auto key : {"__GLX_VENDOR_LIBRARY_NAME", "LIBGL_ALWAYS_SOFTWARE", "GALLIUM_DRIVER",
                           "LP_NUM_THREADS"}) {
      unsetenv(key);
    }
  }
  // remove ROS arguments before passing to QApplication
  std::vector<std::string> non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> non_ros_args_c_strings;
  for (auto &arg : non_ros_args) {
    non_ros_args_c_strings.push_back(&arg.front());
  }
  int non_ros_argc = static_cast<int>(non_ros_args_c_strings.size());

  QApplication qapp(non_ros_argc, non_ros_args_c_strings.data());

  // TODO(wjwwood): use node's logger here in stead
  auto logger = rclcpp::get_logger("rviz2");
  // install logging handlers to route logging through ROS's logging system
  rviz_common::set_logging_handlers([logger](const std::string &msg, const std::string &,
                                             size_t) { RCLCPP_DEBUG(logger, "%s", msg.c_str()); },
                                    [logger](const std::string &msg, const std::string &, size_t) {
                                      RCLCPP_INFO(logger, "%s", msg.c_str());
                                    },
                                    [logger](const std::string &msg, const std::string &, size_t) {
                                      RCLCPP_WARN(logger, "%s", msg.c_str());
                                    },
                                    [logger](const std::string &msg, const std::string &, size_t) {
                                      RCLCPP_ERROR(logger, "%s", msg.c_str());
                                    });

  // Upstream RViz defaults to 4x MSAA. CPU rendering keeps the original
  // scene/models but avoids multisample rasterization and stereo probing.
  if (software) {
    rviz_rendering::RenderSystem::disableAntiAliasing();
  }
  rviz_rendering::RenderSystem::forceNoStereo();
  rviz_common::VisualizerApp vapp(
      std::make_unique<rviz_common::ros_integration::RosClientAbstraction>());
  vapp.setApp(&qapp);
  if (vapp.init(argc, argv)) {
    // Override the display in memory: both modes still load nav_core.rviz.
    // Physical deployment does not load robot meshes unless explicitly enabled.
    for (auto widget : QApplication::topLevelWidgets()) {
      if (auto frame = qobject_cast<rviz_common::VisualizationFrame *>(widget)) {
        auto group = frame->getManager()->getRootDisplayGroup();
        for (int i = 0; i < group->numDisplays(); ++i) {
          auto display = group->getDisplayAt(i);
          if (display->getClassId() == "rviz_default_plugins/RobotModel") {
            display->setEnabled(show_robot_model);
          } else if (display->getClassId() == "rviz_default_plugins/TF") {
            display->setEnabled(show_tf);
          }
        }
      }
    }
    RCLCPP_INFO(logger, "Viewer mode: %s; full robot model: %s; TF: %s",
                software ? "CPU llvmpipe" : "platform OpenGL driver",
                show_robot_model ? "enabled" : "disabled", show_tf ? "enabled" : "disabled");
    return qapp.exec();
  } else {
    return 1;
  }
}
