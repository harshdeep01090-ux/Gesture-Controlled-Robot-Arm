cmake_minimum_required(VERSION 3.16)
project(gesture_arm_view)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_executable(arm_view src/arm_view.cpp)
target_compile_features(arm_view PRIVATE cxx_std_17)
target_link_libraries(arm_view rclcpp::rclcpp rviz_common::rviz_common Qt5::Widgets)

install(TARGETS arm_view DESTINATION lib/${PROJECT_NAME})
ament_package()
