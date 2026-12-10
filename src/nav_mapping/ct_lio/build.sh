#!/usr/bin/env bash
# ROS 2 Humble 离线一键构建；系统依赖从工作空间 deb 包安装。
set -eo pipefail
WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JOBS="${JOBS:-2}"
[[ "$JOBS" =~ ^[1-9][0-9]*$ ]] || { echo 'JOBS 必须是正整数'; exit 1; }
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '缺少 ROS 2 Humble：请先安装 /opt/ros/humble。'; exit 1
fi
if [[ -n "${ROS_DISTRO:-}" && "$ROS_DISTRO" != humble ]]; then
    echo "当前终端加载了 $ROS_DISTRO，请在干净的 Humble 终端运行。"; exit 1
fi
source /opt/ros/humble/setup.bash
# This entry point never uses network repositories.
source /etc/os-release
if [[ "$ID" != ubuntu || "$VERSION_ID" != 22.04 || "$(dpkg --print-architecture)" != amd64 ]]; then
    echo '离线依赖包仅适用于 Ubuntu 22.04 amd64。'; exit 1
fi
# 使用当前环境的 CMake，不写死版本。
CMAKE_BIN="$(command -v "${CMAKE_COMMAND:-cmake}")" || {
    echo '找不到 CMake，请检查 PATH 或 CMAKE_COMMAND。'; exit 1
}
export CMAKE_COMMAND="$CMAKE_BIN"
mkdir -p "$WORKSPACE_DIR/build"
exec > >(tee "$WORKSPACE_DIR/build/build.log") 2>&1
trap 'echo "构建失败（行 $LINENO），参见 build/build.log"' ERR
LIB_DIR="$WORKSPACE_DIR/lib"
SDK_DIR="$WORKSPACE_DIR/SDK"
# ZIP 内含其他机器的 CMake 缓存，仅当路径不匹配时清除该依赖的构建产物。
prepare_build() {
    local source_dir="$1" cache="$1/build/CMakeCache.txt"
    if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$source_dir" "$cache"; then
        echo "清理归档中不可复用的缓存：$source_dir/build"
        rm -rf "$source_dir/build"
    fi
}
configure_build() {
    local source_dir="$1"; shift
    prepare_build "$source_dir"
    "$CMAKE_BIN" -S "$source_dir" -B "$source_dir/build" -DCMAKE_BUILD_TYPE=Release "$@"
    "$CMAKE_BIN" --build "$source_dir/build" --parallel "$JOBS"
}
echo '===================================================='
echo '                    开始编译'
echo "工作空间路径: $WORKSPACE_DIR"
echo '===================================================='
echo '>>> [1/7] 编译 gflags' 
configure_build "$LIB_DIR/gflags" -DBUILD_SHARED_LIBS=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_TESTING=OFF
echo '>>> [2/7] 编译 glog'
configure_build "$LIB_DIR/glog-v0.4.0" -DBUILD_SHARED_LIBS=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
    -DBUILD_TESTING=OFF -Dgflags_DIR="$LIB_DIR/gflags/build"
echo '>>> [3/7] 离线安装 SuiteSparse'
OFFLINE_DIR="$WORKSPACE_DIR/lib/SuiteSparse"
[[ -f "$OFFLINE_DIR/SHA256SUMS" && -f "$OFFLINE_DIR/Packages" ]] || {
    echo '缺少完整离线依赖包 lib/SuiteSparse，请复制完整工作空间。'; exit 1
}
mapfile -t SYSTEM_PACKAGES < "$OFFLINE_DIR/required-packages.txt"
missing=()
for package in "${SYSTEM_PACKAGES[@]}"; do
    [[ "$(dpkg-query -W -f='${Status}' "$package" 2>/dev/null || true)" == 'install ok installed' ]] || missing+=("$package")
done
if ((${#missing[@]})); then
    echo "从工作空间离线安装依赖：${missing[*]}"
    (cd "$OFFLINE_DIR" && sha256sum --check --status SHA256SUMS) || {
        echo '离线依赖文件缺失或校验失败。'; exit 1
    }
    APT_STATE="$WORKSPACE_DIR/build/offline_apt"
    mkdir -p "$APT_STATE/lists/partial" "$APT_STATE/archives/partial"
    printf 'deb [trusted=yes] file:%s ./\n' "${OFFLINE_DIR// /%20}" > "$APT_STATE/sources.list"
    APT_OPTIONS=(-o "Dir::Etc::sourcelist=$APT_STATE/sources.list"
        -o 'Dir::Etc::sourceparts=-' -o "Dir::State::lists=$APT_STATE/lists"
        -o "Dir::Cache::archives=$APT_STATE/archives" -o 'APT::Sandbox::User=root'
        -o 'Acquire::Languages=none' -o 'APT::Get::List-Cleanup=0')
    sudo apt-get "${APT_OPTIONS[@]}" update
    sudo apt-get "${APT_OPTIONS[@]}" --no-install-recommends --no-remove install -y "${missing[@]}"
fi
echo '>>> [4/7] 编译 Ceres 2.1'
configure_build "$LIB_DIR/ceres-solver-2.1.0" -DEXPORT_BUILD_DIR=ON \
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DSCHUR_SPECIALIZATIONS=OFF \
    -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
    -Dgflags_DIR="$LIB_DIR/gflags/build" -Dglog_DIR="$LIB_DIR/glog-v0.4.0/build"
echo '>>> [5/7] 编译 g2o'
configure_build "$LIB_DIR/g2o-20201223_git" -DG2O_BUILD_APPS=OFF \
    -DG2O_BUILD_EXAMPLES=OFF -DBUILD_UNITTESTS=OFF
echo '>>> [6/7] 编译并局部安装 Livox SDK2'
configure_build "$SDK_DIR/Livox-SDK2" -DCMAKE_INSTALL_PREFIX="$SDK_DIR/SDK_ENV"
"$CMAKE_BIN" --install "$SDK_DIR/Livox-SDK2/build"
echo '>>> [7/7] 编译 ROS 2 工作空间'
for entry in 'ct_lio:ct-lio' 'livox_ros_driver2:livox_ros_driver'; do
    package="${entry%%:*}"
    source_name="${entry#*:}"
    cache="$WORKSPACE_DIR/build/$package/CMakeCache.txt"
    if [[ -f "$cache" ]] && ! grep -Fqx "CMAKE_HOME_DIRECTORY:INTERNAL=$WORKSPACE_DIR/src/$source_name" "$cache"; then
        echo "清理不可复用的包缓存：build/$package"
        rm -rf "$WORKSPACE_DIR/build/$package"
    fi
done
cd "$WORKSPACE_DIR"
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS"
export MAKEFLAGS="-j$JOBS -l$JOBS"
"$CMAKE_BIN" --version | head -n 1
# 顶层 COLCON_IGNORE 隔离导航主工作空间；独立构建只扫描本项目源码。
colcon build --base-paths "$WORKSPACE_DIR/src" --event-handlers console_direct+
# 核查最终链接和运行时路径，防止误用其他工作空间或系统同名附带库。
(
source "$WORKSPACE_DIR/install/setup.bash"
/usr/bin/python3 - "$WORKSPACE_DIR" <<'PY_DEPENDENCIES'
from pathlib import Path
import re, subprocess, sys
root = Path(sys.argv[1]).resolve()
link = (root/'build/ct_lio/src/liw/CMakeFiles/ct_lio.liw.dir/link.txt').read_text()
expected = [root/'lib/ceres-solver-2.1.0/build/lib/libceres.a']
expected += [root/f'lib/g2o-20201223_git/lib/libg2o_{name}.so' for name in
             ('stuff', 'core', 'solver_dense', 'solver_csparse', 'csparse_extension', 'types_sba')]
for path in expected:
    if not path.is_file() or str(path) not in link:
        raise SystemExit(f'未使用预期工作空间库: {path}')
files = list((root/'install').rglob('*.so')) + list((root/'lib/g2o-20201223_git/lib').glob('*.so'))
files += [root/'install/ct_lio/lib/ct_lio/ct_lio_eskf', root/'install/ct_lio/lib/ct_lio/ct_lio_eskf_rosbag']
report = []
for path in sorted(set(p.resolve() for p in files)):
    result = subprocess.run(['ldd', str(path)], capture_output=True, text=True)
    report.append(f'{path}\n{result.stdout}{result.stderr}')
    if result.returncode or 'not found' in result.stdout:
        raise SystemExit(f'动态依赖不完整: {path}\n{result.stdout}{result.stderr}')
    for name, target in re.findall(r'^\s*(\S+) => (\S+)', result.stdout, re.M):
        if name.startswith(('libgflags', 'libglog', 'libceres', 'libg2o_', 'liblivox', 'libct_lio')):
            if not Path(target).resolve().is_relative_to(root):
                raise SystemExit(f'依赖越出当前工作空间: {name} => {target}')
(root/'build/dependency_paths.log').write_text('\n'.join(report))
print(f'[依赖核查] Ceres/g2o 链接路径及 {len(set(p.resolve() for p in files))} 个 ELF 的动态依赖通过；详见 build/dependency_paths.log')
PY_DEPENDENCIES
)
echo '===================================================='
echo '      [环境摘要] CMake 真实解析的依赖路径'
echo '===================================================='
grep -E '^(Ceres_DIR|glog_DIR|gflags_DIR|livox_ros_driver2_DIR|G2O_LIBRARY_DIRS|SuiteSparse_CHOLMOD_LIBRARY|CHOLMOD_LIBRARY|LIVOX_LIDAR_SDK_LIBRARY):' \
    build/ct_lio/CMakeCache.txt build/livox_ros_driver2/CMakeCache.txt \
    "$LIB_DIR/ceres-solver-2.1.0/build/CMakeCache.txt" || true
echo "[链接配置] g2o: $LIB_DIR/g2o-20201223_git/lib（与压缩包保留相同组件）"
echo '===================================================='
echo '                    全部编译通过'
echo '===================================================='
echo 'source install/setup.bash'
echo 'ros2 launch ct_lio run_go2.launch.py       # Go2'
echo 'ros2 launch ct_lio run_mid360.launch.py    # Livox MID-360'
