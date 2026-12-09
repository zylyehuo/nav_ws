cmake_minimum_required(VERSION 3.8)
project(ego_planner_2d_go2)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
foreach(dep rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs nav_interfaces)
  find_package(${dep} REQUIRED)
endforeach()
include_directories(${EIGEN3_INCLUDE_DIRS})
foreach(part bspline_opt path_searching GridMap2D plan_manage traj_utils)
  include_directories(algorithm/${part}/include)
endforeach()
include_directories(algorithm/plan_manage/include/plan_manage algorithm/GridMap2D/include/plan_env)
add_executable(local_planner src/local_planner.cpp
  algorithm/traj_utils/src/polynomial_traj.cpp
  algorithm/plan_manage/src/planner_interface.cpp
  algorithm/bspline_opt/src/uniform_bspline.cpp
  algorithm/bspline_opt/src/bspline_optimizer.cpp
  algorithm/bspline_opt/src/gradient_descent_optimizer.cpp
  algorithm/path_searching/src/dyn_a_star.cpp
  algorithm/GridMap2D/src/grid_map.cpp)
target_compile_options(local_planner PRIVATE -O2)
ament_target_dependencies(local_planner rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs nav_interfaces)
install(TARGETS local_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES algorithm/traj_utils/LICENSE DESTINATION share/${PROJECT_NAME}/licenses RENAME traj_utils-LICENSE)
ament_package()
