cmake_minimum_required(VERSION 3.10)
project(rose_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Blob.msg"
)
ament_package()
