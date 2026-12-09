#!/usr/bin/env bash
# Copyright (c) 2026 Yiliang Zhou
# Maintainer: zyl <zyl_0606@163.com>
set -eo pipefail
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-2}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo 'JOBS 必须是正整数'; exit 1; }
[[ -f /opt/ros/humble/setup.bash ]] || { echo '缺少 ROS 2 Humble'; exit 1; }
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
    echo '请在干净的 ROS 2 Humble 终端运行'; exit 1
fi
source /opt/ros/humble/setup.bash
cd "$WORKSPACE_DIR"
mkdir -p build
exec > >(tee "$WORKSPACE_DIR/build/build.log") 2>&1
trap 'echo "构建失败（行 $LINENO），参见 build/build.log"' ERR
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
CMAKE_BIN="$(command -v "${CMAKE_COMMAND:-cmake}")"
configure_build() {
    local source_dir="$1"; shift
    local cache="$source_dir/build/CMakeCache.txt"
    if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$source_dir" "$cache"; then
        echo "清理旧路径缓存：$source_dir/build"
        rm -rf "$source_dir/build"
    fi
    "$CMAKE_BIN" -S "$source_dir" -B "$source_dir/build" -DCMAKE_BUILD_TYPE=Release "$@"
    "$CMAKE_BIN" --build "$source_dir/build" --parallel "$JOBS"
}
echo '>>> [1/4] 编译本地 gflags'
configure_build "$WORKSPACE_DIR/lib/gflags" -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_TESTING=OFF
echo '>>> [2/4] 编译本地 glog'
configure_build "$WORKSPACE_DIR/lib/glog-v0.4.0" -DBUILD_SHARED_LIBS=ON \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_TESTING=OFF \
    -Dgflags_DIR="$WORKSPACE_DIR/lib/gflags/build"
echo '>>> [3/4] 编译并局部安装 Livox SDK2'
configure_build "$WORKSPACE_DIR/SDK/Livox-SDK2" \
    -DCMAKE_INSTALL_PREFIX="$WORKSPACE_DIR/SDK/SDK_ENV"
"$CMAKE_BIN" --install "$WORKSPACE_DIR/SDK/Livox-SDK2/build"
echo '>>> [4/4] 编译 ROS 2 功能包'
for package in basic livox_ros_driver2 super_lio; do
    cache="$WORKSPACE_DIR/build/$package/CMakeCache.txt"
    if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$WORKSPACE_DIR/src/$package" "$cache"; then
        rm -rf "$WORKSPACE_DIR/build/$package"
    fi
done
# 显式从 src 扫描 ROS 包；模块目录下直接 colcon build 同样可用。
colcon build --base-paths "$WORKSPACE_DIR/src" --executor sequential \
    --event-handlers console_direct+ \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=humble -DBUILD_TESTING=OFF
(
source "$WORKSPACE_DIR/install/local_setup.bash"
/usr/bin/python3 - "$WORKSPACE_DIR" <<'PY'
from pathlib import Path
import re
import subprocess
import sys
root = Path(sys.argv[1]).resolve()
files = list((root / 'install').rglob('*.so'))
files += list((root / 'install/super_lio/lib/super_lio').glob('*_node'))
files += list((root / 'SDK/SDK_ENV/lib').glob('*.so'))
report = []
seen = set()
for path in sorted(set(p.resolve() for p in files)):
    result = subprocess.run(['ldd', str(path)], capture_output=True, text=True)
    report.append(f'{path}\n{result.stdout}{result.stderr}')
    if result.returncode or 'not found' in result.stdout:
        raise SystemExit(f'动态依赖缺失：{path}\n{result.stdout}{result.stderr}')
    for name, target in re.findall(r'^\s*(\S+) => (\S+)', result.stdout, re.M):
        if name.startswith(('libgflags', 'libglog', 'liblivox', 'libbasic', 'liblio.')):
            seen.add(name.split('.so')[0])
            if not Path(target).resolve().is_relative_to(root):
                raise SystemExit(f'依赖越出定位工作空间：{name} => {target}')
required = {'libgflags', 'libglog', 'liblivox_lidar_sdk_shared', 'libbasic', 'liblio'}
if not required.issubset(seen):
    raise SystemExit(f'未核查到预期依赖：{required - seen}')
(root / 'build/dependency_paths.log').write_text('\n'.join(report))
print('[依赖核查] 本地 gflags、glog、Livox SDK2 与定位库通过')
PY
)
echo '编译完成：source install/local_setup.bash'
echo 'ros2 launch super_lio go2_odom.launch.py'
