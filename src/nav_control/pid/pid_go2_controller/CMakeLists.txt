cmake_minimum_required(VERSION 3.8)
project(pid_go2_controller)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_trajectory REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(pid_go2_controller
  src/pid_go2_controller.cpp
  src/path_progress.cpp
  src/path_reference.cpp
  src/plan_input.cpp
  src/velocity_control.cpp
)
target_include_directories(pid_go2_controller PRIVATE include)
ament_target_dependencies(pid_go2_controller
  nav_trajectory
  geometry_msgs
  nav_msgs
  nav_interfaces
  rclcpp
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)
target_link_libraries(pid_go2_controller Eigen3::Eigen)

install(TARGETS pid_go2_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
