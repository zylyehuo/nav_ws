cmake_minimum_required(VERSION 3.8)
project(nav_resource)

find_package(ament_cmake REQUIRED)

install(DIRECTORY 2D 3D DESTINATION share/${PROJECT_NAME})

ament_package()
