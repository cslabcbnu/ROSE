cmake_minimum_required(VERSION 3.8)
project(rose_tl_test)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(tl_talker src/tl_talker.cpp)
ament_target_dependencies(tl_talker rclcpp sensor_msgs)

add_executable(tl_listener src/tl_listener.cpp)
ament_target_dependencies(tl_listener rclcpp sensor_msgs)

install(TARGETS tl_talker tl_listener DESTINATION lib/${PROJECT_NAME})

ament_package()
