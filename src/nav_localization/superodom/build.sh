#!/usr/bin/env bash
# Copyright (c) 2026 Yiliang Zhou
set -eo pipefail
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-2}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo 'JOBS 必须是正整数'; exit 1; }
# Re-enter without previously sourced ROS overlays, including other localization workspaces.
if [[ "${SUPERODOM_BUILD_CLEAN:-}" != 1 ]]; then
    exec env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \
        -u LD_LIBRARY_PATH -u PYTHONPATH SUPERODOM_BUILD_CLEAN=1 bash "$0" "$@"
fi
source /opt/ros/humble/setup.bash
cd "$WORKSPACE_DIR"
mkdir -p build
exec > >(tee build/build.log) 2>&1
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
cmake -S SDK/Livox-SDK2 -B SDK/Livox-SDK2/build \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$WORKSPACE_DIR/SDK/SDK_ENV"
cmake --build SDK/Livox-SDK2/build --parallel "$JOBS"
cmake --install SDK/Livox-SDK2/build
colcon build --base-paths "$WORKSPACE_DIR/src" --packages-up-to super_odometry \
    --executor sequential --event-handlers console_direct+ \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble -DBUILD_TESTING=OFF \
    -DLIVOX_LIDAR_SDK_LIBRARY="$WORKSPACE_DIR/SDK/SDK_ENV/lib/liblivox_lidar_sdk_shared.so" \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$WORKSPACE_DIR/SDK/SDK_ENV/include"
