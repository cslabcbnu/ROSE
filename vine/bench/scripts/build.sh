#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
set -e
source /opt/ros/jazzy/setup.bash
cd /root/netpath_bench/ws
colcon build --packages-select npbench --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo 2>&1 | tail -5
