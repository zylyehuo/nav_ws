cmake_minimum_required(VERSION 3.8)
project(rviz_plugins)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(rviz_ogre_vendor REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(${PROJECT_NAME} SHARED
  src/goal_tool.cpp
  src/config_display.cpp
  src/config_overlay.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  geometry_msgs
  rviz_common
  rviz_rendering
  pluginlib
)
target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
  rviz_ogre_vendor::OgreMain
  rviz_ogre_vendor::OgreOverlay
)

pluginlib_export_plugin_description_file(rviz_common plugins.xml)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
# Shared RViz application: CPU deployment or GPU simulation, same plugins/config.
add_executable(nav_rviz src/nav_rviz.cpp)
target_compile_features(nav_rviz PUBLIC cxx_std_17)
ament_target_dependencies(nav_rviz rclcpp rviz_common rviz_rendering)
target_link_libraries(nav_rviz Qt5::Widgets)

install(TARGETS nav_rviz DESTINATION lib/${PROJECT_NAME})

ament_package()
