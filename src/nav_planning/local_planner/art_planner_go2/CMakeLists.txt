cmake_minimum_required(VERSION 3.16)
project(art_planner_go2)
set(CMAKE_CXX_STANDARD 17)
# Apply the build mode to the private ODE collision library as well as the
# planner. A target-local -O2 leaves ODE unoptimized in a default colcon build,
# reducing the collision checks available within ART's fixed planning budget.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
 set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "srv/CostQuery.srv" DEPENDENCIES std_msgs)
foreach(dep rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs nav_interfaces nav_trajectory grid_map_core grid_map_ros grid_map_msgs)
 find_package(${dep} REQUIRED)
endforeach()
find_package(ompl REQUIRED)
find_package(OpenCV REQUIRED)
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(ODE_WITH_DEMOS OFF CACHE BOOL "" FORCE)
set(ODE_WITH_TESTS OFF CACHE BOOL "" FORCE)
# ODE resets CMake policies to its older minimum; choose GL dispatch explicitly.
set(OpenGL_GL_PREFERENCE GLVND)
add_subdirectory(third_party/ode EXCLUDE_FROM_ALL)
file(GLOB_RECURSE ART_SOURCES CONFIGURE_DEPENDS algorithm/src/*.cpp)
add_executable(local_planner src/local_planner.cpp ${ART_SOURCES})
target_include_directories(local_planner PRIVATE algorithm/include ${OMPL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(local_planner ODE ${OMPL_LIBRARIES} ${OpenCV_LIBRARIES})
target_compile_options(local_planner PRIVATE -O2)
ament_target_dependencies(local_planner rclcpp sensor_msgs geometry_msgs nav_msgs std_msgs nav_interfaces nav_trajectory grid_map_core grid_map_ros grid_map_msgs)
rosidl_get_typesupport_target(cost_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(local_planner "${cost_typesupport}")
install(PROGRAMS motion_cost/cost_query_server.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY motion_cost/predictor motion_cost/models motion_cost/runtime DESTINATION lib/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
install(TARGETS local_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# Upstream CPU elevation mapping is private to this planner integration.
foreach(dep message_filters pcl_ros std_srvs tf2_ros tf2_eigen tf2_geometry_msgs)
 find_package(${dep} REQUIRED)
endforeach()
find_package(PCL REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
set(ELEVATION_ROOT third_party/elevation_mapping)
file(GLOB ELEVATION_SOURCES ${ELEVATION_ROOT}/src/sensor_processors/*.cpp ${ELEVATION_ROOT}/src/input_sources/*.cpp)
add_executable(elevation_mapping
 ${ELEVATION_ROOT}/src/elevation_mapping_node.cpp
 ${ELEVATION_ROOT}/src/ElevationMapping.cpp
 ${ELEVATION_ROOT}/src/ElevationMap.cpp
 ${ELEVATION_ROOT}/src/RobotMotionMapUpdater.cpp
 ${ELEVATION_ROOT}/src/PointXYZRGBConfidenceRatio.cpp
 ${ELEVATION_SOURCES})
target_include_directories(elevation_mapping PRIVATE ${ELEVATION_ROOT}/include third_party/kindr/include third_party/kindr_ros/include ${PCL_INCLUDE_DIRS})
target_link_libraries(elevation_mapping ${PCL_LIBRARIES} ${Boost_LIBRARIES})
target_compile_options(elevation_mapping PRIVATE -O2)
ament_target_dependencies(elevation_mapping rclcpp grid_map_core grid_map_ros grid_map_msgs message_filters pcl_ros sensor_msgs nav_msgs geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_eigen tf2_geometry_msgs)
install(TARGETS elevation_mapping DESTINATION lib/${PROJECT_NAME})
ament_package()
