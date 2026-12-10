cmake_minimum_required(VERSION 3.8)
project(fixed_route_planner)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/fixed_route_planner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME fixed_route_planner
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

ament_package()
