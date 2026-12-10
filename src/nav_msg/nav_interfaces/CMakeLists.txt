cmake_minimum_required(VERSION 3.8)
project(nav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/NavPlan.msg"
  "msg/NavGoal.msg"
  "msg/NavStop.msg"
  "msg/NavStatus.msg"
  "msg/NavPlanStatus.msg"
  DEPENDENCIES nav_msgs geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})

ament_package()
