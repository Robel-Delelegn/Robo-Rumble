# Unitree's message package (github.com/unitreerobotics/unitree_ros2, commit 668d1ec, BSD 3-Clause).
# The messages are unchanged. This build file is shortened: it leaves out the files for RTI Connext.
cmake_minimum_required(VERSION 3.8)
project(unitree_go)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
file(GLOB MESSAGES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} msg/*.msg)
rosidl_generate_interfaces(${PROJECT_NAME} ${MESSAGES} DEPENDENCIES geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
