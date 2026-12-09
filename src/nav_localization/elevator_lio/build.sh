#!/usr/bin/env bash
set -eo pipefail
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-2}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo 'JOBS must be positive'; exit 1; }
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd "$WORKSPACE_DIR"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
cmake -S SDK/Livox-SDK2 -B SDK/Livox-SDK2/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$WORKSPACE_DIR/SDK/SDK_ENV"
cmake --build SDK/Livox-SDK2/build --parallel "$JOBS"
cmake --install SDK/Livox-SDK2/build
colcon build --base-paths src --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
