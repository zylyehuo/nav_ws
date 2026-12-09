#!/usr/bin/env bash
set -eo pipefail
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-2}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo 'JOBS must be positive'; exit 1; }
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
source /opt/ros/humble/setup.bash
cd "$WORKSPACE_DIR"
mkdir -p "src/ligo/Log"
PREFIX="$WORKSPACE_DIR/lib/local"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
export MAKEFLAGS="-j$JOBS -l$JOBS"
export CMAKE_PREFIX_PATH="$PREFIX:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$PREFIX/lib:${LD_LIBRARY_PATH:-}"
build_dep() {
 local name="$1"; shift
 local cache="lib/build/$name/CMakeCache.txt"
 if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$WORKSPACE_DIR/lib/$name" "$cache"; then
   rm -f "$cache"
   rm -rf "lib/build/$name/CMakeFiles"
 fi
 cmake -S "lib/$name" -B "lib/build/$name" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" -DCMAKE_INSTALL_RPATH="$PREFIX/lib" -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON "$@"
 cmake --build "lib/build/$name" --parallel "$JOBS"
 cmake --install "lib/build/$name"
}
build_dep Livox-SDK2
build_dep gflags -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF -DBUILD_gflags_LIB=ON -DBUILD_gflags_nothreads_LIB=OFF
build_dep glog-v0.4.0 -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF -DWITH_GFLAGS=ON
build_dep Sophus -DBUILD_SOPHUS_TESTS=OFF -DBUILD_SOPHUS_EXAMPLES=OFF
build_dep ceres-solver -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF -DUSE_CUDA=OFF -DBUILD_SHARED_LIBS=ON
build_dep gtsam -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_PYTHON=OFF
colcon build --base-paths src --executor sequential --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DDISTRO_ROS=humble "-DCMAKE_INSTALL_RPATH=$PREFIX/lib" "-DLIVOX_LIDAR_SDK_LIBRARY=$PREFIX/lib/liblivox_lidar_sdk_shared.so" "-DLIVOX_LIDAR_SDK_INCLUDE_DIR=$PREFIX/include"
