#!/bin/sh
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# Standalone (no-ROS) unit test for rose_introspection flatten/restore.
# Compiles against stub rosidl/rmw headers; rose_ioctl.h and the
# rose_introspection sources come from the repo itself.
set -e
cd "$(dirname "$0")"
g++ -std=c++17 -Wall -Wextra \
  -I stub -I ../../include/rmw_rose_cpp -I ../../include \
  -o test_introspection test_introspection.cpp ../../src/rose_introspection.cpp
./test_introspection
