cmake_minimum_required(VERSION 3.8)
project(nav_core)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(nav_core
  src/nav_task.cpp
  src/plan_routing.cpp
  src/task_state.cpp
  src/task_visualization.cpp
)
target_include_directories(nav_core PRIVATE include)
ament_target_dependencies(nav_core
  rclcpp
  nav_interfaces
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  std_srvs
  tf2_ros
)

add_executable(odom_robo src/odom_robo.cpp)
ament_target_dependencies(odom_robo rclcpp nav_msgs)
target_link_libraries(odom_robo Eigen3::Eigen)

install(TARGETS nav_core odom_robo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
