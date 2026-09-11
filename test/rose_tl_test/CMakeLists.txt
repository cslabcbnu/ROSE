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

# Publishes the same messages with the payload adopted from a dma-buf
# (udmabuf standing in for a device), through rose_adopt_dmabuf.
add_executable(adopt_talker src/adopt_talker.cpp)
ament_target_dependencies(adopt_talker rclcpp sensor_msgs)

# Subscribes with loans and exports each message to a "device" through
# rose_export_taken_dmabuf, verifying the bytes through the dma-buf.
add_executable(export_listener src/export_listener.cpp)
ament_target_dependencies(export_listener rclcpp sensor_msgs)

# Publish-to-callback latency pair (steady clock in header.stamp, same host).
add_executable(lat_talker src/lat_talker.cpp)
ament_target_dependencies(lat_talker rclcpp sensor_msgs)
add_executable(lat_listener src/lat_listener.cpp)
ament_target_dependencies(lat_listener rclcpp sensor_msgs)

install(TARGETS tl_talker tl_listener adopt_talker export_listener lat_talker lat_listener
  DESTINATION lib/${PROJECT_NAME})

ament_package()
