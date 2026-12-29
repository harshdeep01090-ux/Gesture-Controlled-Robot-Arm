cmake_minimum_required(VERSION 3.8)
project(gesture_arm_description NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz config
  DESTINATION share/${PROJECT_NAME})

ament_package()
