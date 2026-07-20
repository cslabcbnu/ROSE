#!/usr/bin/env bash
# Rebuild the rmw workspace. RMW_IMPLEMENTATION must NOT be set at build
# time: rmw_implementation_cmake resolves it during configure and fails on
# unregistered implementations like ours (we load via dlopen at runtime).
set -euo pipefail
cd /root/rose_ws
env -u RMW_IMPLEMENTATION -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH bash -c '
  source /opt/ros/jazzy/setup.bash
  rm -rf build install log
  colcon build
'
echo "done — now: source install/setup.bash && export RMW_IMPLEMENTATION=rmw_rose_cpp"