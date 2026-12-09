cmake_minimum_required(VERSION 3.16)
project(ego_planner_3d_go2)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
foreach(dep
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  nav_interfaces
  pcl_conversions
  cv_bridge
  message_filters)
  find_package(${dep} REQUIRED)
endforeach()
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(Eigen3 REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Bspline.msg"
  "msg/MultiBsplines.msg"
  "msg/DataDisp.msg"
  DEPENDENCIES
  std_msgs
  geometry_msgs)
foreach(part plan_manage plan_env bspline_opt path_searching traj_utils)
  include_directories(algorithm/${part}/include)
endforeach()
include_directories(${EIGEN3_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})
add_executable(local_planner
  algorithm/plan_manage/src/ego_planner_node.cpp
  algorithm/plan_manage/src/ego_replan_fsm.cpp
  algorithm/plan_manage/src/planner_manager.cpp
  algorithm/plan_env/src/obj_predictor.cpp
  algorithm/traj_utils/src/polynomial_traj.cpp
  algorithm/plan_env/src/grid_map.cpp
  algorithm/plan_env/src/raycast.cpp
  algorithm/bspline_opt/src/bspline_optimizer.cpp
  algorithm/bspline_opt/src/uniform_bspline.cpp
  algorithm/path_searching/src/dyn_a_star.cpp
  algorithm/traj_utils/src/planning_visualization.cpp)
target_compile_options(local_planner PRIVATE -O2)
target_link_libraries(local_planner ${PCL_LIBRARIES})
ament_target_dependencies(local_planner
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  nav_interfaces
  pcl_conversions
  cv_bridge
  message_filters)
rosidl_get_typesupport_target(typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(local_planner ${typesupport})
install(TARGETS local_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_package()
