#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
set -e
source /opt/ros/jazzy/setup.bash
NP_ROOT=${NP_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}
# The workspace is $NP_ROOT/ws with npbench in its src/ (a link to ../npbench will do).
mkdir -p "$NP_ROOT/ws/src"; [ -e "$NP_ROOT/ws/src/npbench" ] || ln -s ../../npbench "$NP_ROOT/ws/src/npbench"
cd "$NP_ROOT/ws"
colcon build --packages-select npbench --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo 2>&1 | tail -5
