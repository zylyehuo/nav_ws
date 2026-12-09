cmake_minimum_required(VERSION 3.8)
project(gnss_comm)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -fPIC")

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

set(CMAKE_MODULE_PATH ${PROJECT_SOURCE_DIR}/cmake)
find_package(Eigen3 3.3.3 REQUIRED)
find_package(Glog REQUIRED)

# Generate ROS2 messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GnssTimeMsg.msg"
  "msg/GnssEphemMsg.msg"
  "msg/GnssGloEphemMsg.msg"
  "msg/GnssMeasMsg.msg"
  "msg/GnssObsMsg.msg"
  "msg/GnssBestXYZMsg.msg"
  "msg/GnssPVTSolnMsg.msg"
  "msg/GnssSvsMsg.msg"
  "msg/GnssTimePulseInfoMsg.msg"
  "msg/StampedFloat64Array.msg"
  DEPENDENCIES std_msgs
)

# Build library
file(GLOB_RECURSE source_files ${PROJECT_SOURCE_DIR}/src/*.cpp)
set(LIBRARY_NAME ${PROJECT_NAME}_lib)
add_library(${LIBRARY_NAME} ${source_files})

target_include_directories(${LIBRARY_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/gnss_comm>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIR}
  ${GLOG_INCLUDE_DIR}
)

ament_target_dependencies(${LIBRARY_NAME}
  rclcpp
  std_msgs
)

target_link_libraries(${LIBRARY_NAME} ${GLOG_LIBRARIES})

# Make sure the message generation happens before building the library
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(${LIBRARY_NAME} "${cpp_typesupport_target}")

# Install library
install(TARGETS ${LIBRARY_NAME}
  EXPORT export_${LIBRARY_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install header files
install(DIRECTORY include/
  DESTINATION include
)

# Export dependencies
ament_export_include_directories(include)
ament_export_libraries(${LIBRARY_NAME})
ament_export_targets(export_${LIBRARY_NAME})
ament_export_dependencies(
  rclcpp
  std_msgs
  rosidl_default_runtime
)

ament_package()
