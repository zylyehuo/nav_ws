## 构建 CT-LIO

从桌面新开一个终端，仅加载 ROS 2 Humble。CT-LIO 自带 Livox 驱动，请在这个终端编译，另开终端加载 `install/setup.bash` 并运行节点。colcon 会把构建终端中已加载的工作空间记录到生成的 setup 脚本中。

首次构建

```bash
cd ~/nav_ws/src/nav_mapping/ct_lio
source /opt/ros/humble/setup.bash
./build.sh
```

首次构建完成后，在同一构建终端执行 `colcon build` 即可增量编译。

【note1：适用 Ubuntu 22.04 x86_64 + ROS 2 Humble desktop。正常使用不需要删除文件或修改路径，直接运行 build.sh 即可。】

【note2：可以根据电脑性能调整编译核数，例如 `JOBS=1 ./build.sh`；默认使用 2 核。CMake 从当前环境自动获取，不写死版本。】

【note3：编译顺序为 gflags → glog → SuiteSparse → Ceres 2.1 → g2o → Livox SDK2 → ROS 2 工作空间。保留增量编译，不在每次运行时清空 build。】

【note4：gflags、glog、Ceres、g2o 在 lib 中编译，SDK2 局部安装到 SDK/SDK_ENV，ROS 2 包安装到 install。SuiteSparse 是例外：使用 lib/SuiteSparse 中的 Ubuntu 22.04 离线 deb 安装到系统目录，缺失时需要 sudo。其他系统依赖不携带，缺失后按实际报错补齐；脚本不联网下载。】

【note5：具体编译选项可以在 build.sh 中调整。工作空间使用 build、install、log；不需要额外的 colcon 默认配置文件。ROS 包的本地依赖路径由各自 CMakeLists.txt 根据工作空间位置获取。首次执行 build.sh 准备附带库，后续 build.sh 与直接 colcon build 共用同一套构建产物。】

【note6：结束显示实际依赖路径及“全部编译通过”，日志见 build/build.log。例如：

```text
====================================================
      [环境摘要] CMake 真实解析的依赖路径
====================================================
gflags_DIR: .../lib/gflags/build
glog_DIR: .../lib/glog-v0.4.0/build
Ceres_DIR: .../lib/ceres-solver-2.1.0/build
LIVOX_LIDAR_SDK_LIBRARY: .../SDK/SDK_ENV/lib/liblivox_lidar_sdk_shared.so
[链接配置] g2o: .../lib/g2o-20201223_git/lib（与压缩包保留相同组件）
====================================================
                    全部编译通过
====================================================
```

SuiteSparse 为系统级离线安装，显示 /usr/lib/... 属正常预期。】

step2：加载环境并启动

```bash
source ./install/setup.bash
ros2 launch ct_lio run_eskf_hesai.launch.py
# Robosense 点云
ros2 launch ct_lio run_eskf_rslidar.launch.py
```

launch 启动建图和 RViz2，传感器驱动需另外启动。话题、点云类型和外参在 `src/ct-lio/config/` 对应 YAML 中设置。注意 `mapping_hesai.yaml` 当前 lidar_type 为 2，需匹配实际点云字段。

修改配置后，在根目录执行 `colcon build` 同步到 install，再重新启动。只修改 YAML 不会重新编译 C++；也可直接加载源码配置：

```bash
ros2 launch ct_lio run_eskf_rslidar.launch.py \
  config_path:="$(pwd)/src/ct-lio/config/mapping_rslidar.yaml"
```

回放 rosbag2 时，在两个终端分别运行：

```bash
# 终端 1，先 source ./install/setup.bash
ros2 launch ct_lio run_eskf_rslidar.launch.py use_sim_time:=true
# 终端 2，先 source ./install/setup.bash
ros2 bag play /路径/rosbag2目录 --clock
```

处理完成后按 Ctrl+C 正常退出。Go2 和 MID-360 入口分别将地图保存到包内的 `PCD/map.pcd` 和 `PCD/mid360_map.pcd`。目录会自动创建。使用 `map_path:=文件名.pcd` 可以在该目录保存另一张地图，使用相同文件名会覆盖已有地图。

降采样修改现有 YAML 中的参数：

- `preprocess.point_filter_num`：默认 1；2 表示每两个点保留一个，可减少进入算法的点数和累积点云增长速度，不减少话题传输流量。Robosense 分支已启用此参数，过度抽点会影响配准。
- `odometry.map_save_leaf_size`：当前 0.10 米，0 关闭；调大可减少保存地图点数，仅在退出保存时生效，不降低运行期间累积内存。
- `save_pcd: true` 和 RViz 的 `Decay Time: 10000` 保持不变。

新电脑复制源码、lib、SDK 和 build.sh；建议不复制旧电脑的 build、install、log、附带库的 build 及 SDK/SDK_ENV，执行 build.sh 重新生成。原始 zip 仅用于比对。

运行验证：本机此前已用 `rosbag2_2026_11_25-15_31_21` 完整回放并保存地图。Robosense 转换器现按消息字段类型兼容 FLOAT32 和 UINT8 intensity，保留浮点强度，不改动坐标与时间戳处理。两种类型的强度值、坐标和时间戳已通过定向验证；修复后该包约 12 秒回放处理 107 帧，无 intensity 字段匹配告警，节点正常退出并保存地图。这不代表建图精度或另一台干净电脑的离线安装已验证。

依赖路径：gflags、glog、Ceres、g2o、Livox SDK 使用工作空间构建产物。g2o 按对照压缩包保留 stuff、core、solver_dense、solver_csparse、csparse_extension、types_sba 链接项；是否出现在最终 ELF 的 NEEDED 列表取决于链接器是否保留该依赖，不能用列表缺失代替源码及间接依赖核查。ROS 2、PCL、OpenCV、SuiteSparse 等仍为系统依赖。

build.sh 在构建完成后自动核查 Ceres/g2o 的链接路径及已安装程序、共享库和 g2o 库的动态依赖。附带库解析到当前工作空间以外或出现缺失库时会报错；实际解析路径见 `build/dependency_paths.log`。该核查对应构建时加载 install/setup.bash 的环境，后续改变 LD_LIBRARY_PATH 等环境设置仍可能影响运行时加载。
