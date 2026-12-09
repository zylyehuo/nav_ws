cmake_minimum_required(VERSION 3.16)
project(basic VERSION 2.0 LANGUAGES CXX C)

# Resolve bundled dependencies relative to this standalone workspace.
get_filename_component(LOC_WORKSPACE "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(gflags_DIR "${LOC_WORKSPACE}/lib/gflags/build" CACHE PATH "Local gflags" FORCE)
set(glog_DIR "${LOC_WORKSPACE}/lib/glog-v0.4.0/build" CACHE PATH "Local glog" FORCE)
set(CMAKE_INSTALL_RPATH "${LOC_WORKSPACE}/lib/gflags/build/lib;${LOC_WORKSPACE}/lib/glog-v0.4.0/build;${LOC_WORKSPACE}/SDK/SDK_ENV/lib")
find_package(gflags REQUIRED CONFIG PATHS "${gflags_DIR}" NO_DEFAULT_PATH)


set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE STRING "Suppress developer warnings" FORCE)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -pthread -fexceptions -flto=auto")
set(CMAKE_C_FLAGS_RELEASE "-O3 -Wall -fPIC")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(glog REQUIRED CONFIG PATHS "${glog_DIR}" NO_DEFAULT_PATH)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(PCL REQUIRED)

file(GLOB_RECURSE BASIC_SOURCES "src/*.cpp")
file(GLOB_RECURSE BASIC_HEADERS "include/*.h" "include/*.hpp")

add_library(${PROJECT_NAME} SHARED
  ${BASIC_SOURCES}
  ${BASIC_HEADERS}
)

ament_target_dependencies(${PROJECT_NAME}
  PUBLIC
  rclcpp
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  # 移除了无效的 ${Glog_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  PUBLIC
  Eigen3::Eigen
  ${PCL_LIBRARIES}
  gflags
  glog::glog   # 【关键修改】使用 CMake Target 而不是直接写 glog
  pthread
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp Eigen3 PCL gflags glog)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
