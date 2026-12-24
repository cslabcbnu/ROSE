# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
cmake_minimum_required(VERSION 3.10)
project(rmw_rose_cpp)

# ROSE: kernel-owned Topic Runtime rmw implementation.

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rmw REQUIRED)
find_package(rcutils REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rosidl_runtime_c REQUIRED)
find_package(rosidl_typesupport_introspection_c REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

# rmw implementations are loaded via dlopen, so they MUST be shared libraries.
set(BUILD_SHARED_LIBS ON)

add_library(rmw_rose_cpp SHARED
  # infrastructure
  src/identifier.cpp
  src/rmw_init.cpp
  src/rmw_node.cpp
  src/rmw_guard_condition.cpp
  src/rmw_wait.cpp
  src/rmw_event_callbacks.cpp
  src/rmw_gid.cpp
  src/rmw_qos.cpp
  src/rmw_features.cpp
  src/rmw_graph.cpp
  # data plane
  src/rmw_publisher.cpp
  src/rmw_subscription.cpp
  src/rmw_publish.cpp
  src/rmw_take.cpp
  src/rose_introspection.cpp
  # delegation to rmw_fastrtps_cpp
  src/rmw_service.cpp
  src/rmw_serialization.cpp
  src/rose_delegate.cpp
  src/rose_bridge.cpp
  # generated: UNSUPPORTED stubs for every rmw entry point not defined above
  src/rmw_stubs.cpp
)

target_include_directories(rmw_rose_cpp PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)

ament_target_dependencies(rmw_rose_cpp
  rmw
  rcutils
  rcpputils
  rosidl_runtime_c
  rosidl_typesupport_introspection_c
  rosidl_typesupport_introspection_cpp
)

target_link_libraries(rmw_rose_cpp dl)

# Register as an rmw implementation so RMW_IMPLEMENTATION=rmw_rose_cpp resolves.
find_package(rmw_implementation_cmake QUIET)
configure_rmw_library(rmw_rose_cpp)

ament_export_libraries(rmw_rose_cpp)
ament_export_dependencies(
  rmw rcutils rcpputils rosidl_runtime_c
  rosidl_typesupport_introspection_c rosidl_typesupport_introspection_cpp)

install(
  TARGETS rmw_rose_cpp
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_package()
