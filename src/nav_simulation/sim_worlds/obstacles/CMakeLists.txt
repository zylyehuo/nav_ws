cmake_minimum_required(VERSION 3.8)
project(obstacles_world)

find_package(ament_cmake REQUIRED)

ament_environment_hooks(hooks/resource_path.dsv.in)

install(DIRECTORY worlds meshes DESTINATION share/${PROJECT_NAME})

ament_package()
