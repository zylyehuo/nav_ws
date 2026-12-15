cmake_minimum_required(VERSION 3.16)
project(go2_sim)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(go2_description REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-plugin1 REQUIRED COMPONENTS register)

add_library(fortress_serialization SHARED src/fortress_serialization.cpp)
target_link_libraries(fortress_serialization ignition-gazebo6::ignition-gazebo6)

install(TARGETS fortress_serialization LIBRARY DESTINATION lib)

add_library(go2_planar_system SHARED src/planar_system.cpp)
target_include_directories(go2_planar_system PRIVATE include)
target_link_libraries(go2_planar_system
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
)

add_library(go2_locomotion_system SHARED src/locomotion_system.cpp)
target_link_libraries(go2_locomotion_system
  ignition-gazebo6::ignition-gazebo6
  ignition-plugin1::register
)

install(TARGETS go2_planar_system go2_locomotion_system LIBRARY DESTINATION lib)
install(DIRECTORY models/ DESTINATION share/${PROJECT_NAME}/models)
install(DIRECTORY launch config policy DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/keyboard.py scripts/locomotion.py DESTINATION lib/${PROJECT_NAME})

add_executable(joint_commands src/joint_commands.cpp)
ament_target_dependencies(joint_commands rclcpp sensor_msgs std_msgs)
target_link_libraries(joint_commands ignition-gazebo6::ignition-gazebo6)

install(TARGETS joint_commands DESTINATION lib/${PROJECT_NAME})

add_executable(sensors src/sensors.cpp)
ament_target_dependencies(sensors rclcpp sensor_msgs)

install(TARGETS sensors DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(terrain_assist test/test_terrain_assist.py)
endif()

ament_package()
