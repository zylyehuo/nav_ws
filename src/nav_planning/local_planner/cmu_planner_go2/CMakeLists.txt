cmake_minimum_required(VERSION 3.16)
project(cmu_planner_go2)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
foreach(dep
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  nav_interfaces
  nav_trajectory
  pcl_conversions
  tf2)
  find_package(${dep} REQUIRED)
endforeach()
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
foreach(target local_planner terrain_analysis)
  add_executable(${target} src/${target}.cpp)
  target_include_directories(${target} PRIVATE ${PCL_INCLUDE_DIRS})
  target_link_libraries(${target} ${PCL_LIBRARIES})
  target_compile_options(${target} PRIVATE -O2)
  ament_target_dependencies(${target}
    rclcpp
    sensor_msgs
    geometry_msgs
    nav_msgs
    std_msgs
    nav_interfaces
    nav_trajectory
    pcl_conversions
    tf2)
  install(TARGETS ${target} DESTINATION lib/${PROJECT_NAME})
endforeach()
install(DIRECTORY launch config paths DESTINATION share/${PROJECT_NAME})
ament_package()
