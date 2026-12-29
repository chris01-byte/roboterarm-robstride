cmake_minimum_required(VERSION 3.8)
project(roboterarm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Ergebnis.msg"
  "action/Holen.action"
  "action/Abstellen.action"
  "action/Haltung.action"
  DEPENDENCIES action_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
