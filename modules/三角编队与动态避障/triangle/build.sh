#!/bin/bash
set -e
cd ~/bicycle_ws
source /opt/ros/humble/setup.bash
unset RMW_IMPLEMENTATION
cmake -DRMW_IMPLEMENTATION=rmw_fastrtps_cpp -S triangle -B triangle/build -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build triangle/build
