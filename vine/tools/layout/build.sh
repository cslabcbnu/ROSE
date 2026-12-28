#!/bin/bash
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
# Copyright (c) 2026 Heeseung Jo, AngryOvO
# build.sh : compile layout_dump against the installed Jazzy
R=/opt/ros/jazzy; INC=""; for d in $R/include/*; do INC="$INC -I$d"; done
LIBS=""; for p in sensor_msgs nav_msgs geometry_msgs std_msgs builtin_interfaces; do LIBS="$LIBS -l${p}__rosidl_typesupport_introspection_cpp -l${p}__rosidl_typesupport_cpp"; done
g++ -std=c++17 -O1 layout_dump.cpp -o layout_dump $INC -L$R/lib $LIBS -lrosidl_typesupport_introspection_cpp -lrosidl_typesupport_cpp -lrosidl_runtime_c -lrcutils -Wl,-rpath,$R/lib 2>&1 | grep -E 'error|undefined' | head -5
uname -m; LD_LIBRARY_PATH=$R/lib ./layout_dump > out_$(uname -m).txt && LD_LIBRARY_PATH=$R/lib ./layout_dump v > full_$(uname -m).txt; wc -l out_$(uname -m).txt full_$(uname -m).txt
