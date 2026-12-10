cmake_minimum_required(VERSION 3.8)
project(nav_trajectory)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(nav_trajectory SHARED src/uniform_bspline.cpp)
target_include_directories(nav_trajectory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(nav_trajectory Eigen3::Eigen)

install(TARGETS nav_trajectory EXPORT export_nav_trajectory
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_nav_trajectory HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)

ament_package()
