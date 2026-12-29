cmake_minimum_required(VERSION 3.8)
project(gesture_arm_moveit_config NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config rviz
  DESTINATION share/${PROJECT_NAME})

ament_package()
