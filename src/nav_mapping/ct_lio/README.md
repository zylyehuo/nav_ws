# CT-LIO

## 构建

从桌面新开一个终端，仅加载 ROS 2 Humble。CT-LIO 自带 Livox 驱动，请在这个终端编译，另开终端加载 `install/setup.bash` 并运行节点。colcon 会把构建终端中已加载的工作空间记录到生成的 setup 脚本中。

```bash
cd ~/nav_ws/src/nav_mapping/ct_lio
source /opt/ros/humble/setup.bash
./build.sh
```

构建环境为 Ubuntu 22.04 x86_64 和 ROS 2 Humble Desktop。默认并行度为 2，可用 `JOBS=1 ./build.sh` 降低内存占用。首次构建后，在只加载 Humble 的终端运行 `colcon build` 即可增量编译。

脚本依次准备 gflags、glog、SuiteSparse、Ceres 2.1、g2o、Livox SDK2 和 ROS 2 包。gflags、glog、Ceres 和 g2o 在 `lib/` 下构建，Livox SDK2 安装到 `SDK/SDK_ENV/`。缺少 SuiteSparse 时，脚本使用 `sudo` 从仓库附带的 Ubuntu 22.04 离线 deb 安装。构建日志位于 `build/build.log`。

## 启动建图

在新终端进入 `~/nav_ws/src/nav_mapping/ct_lio` 并执行 `source install/setup.bash`。根据雷达选择一个入口，传感器驱动或数据包单独启动。

| 雷达 | 启动命令 | 配置 |
| --- | --- | --- |
| Go2 雷达 | `ros2 launch ct_lio run_go2.launch.py` | [mapping_go2.yaml](src/ct-lio/config/mapping_go2.yaml) |
| Livox MID-360 | `ros2 launch ct_lio run_mid360.launch.py` | [mapping_mid360.yaml](src/ct-lio/config/mapping_mid360.yaml) |

两个入口默认启动 RViz，可用 `rviz:=false` 关闭。MID-360 入口默认使用仿真时钟，回放数据包时在另一个终端执行 `ros2 bag play /path/to/rosbag --clock`；接实时驱动时添加 `use_sim_time:=false`。Go2 入口默认使用系统时钟，接 Gazebo 时添加 `use_sim_time:=true`。

Go2 仿真中，等机器人落地站稳后再启动 CT-LIO。保持静止，看到 `IMU 初始化成功` 后再开始行走。[静止初始化](src/ct-lio/src/algo/static_imu_init.cc)会在收到超过 1 秒的 IMU 数据后检查角速度和加速度的方差。若录制包含落地冲击，可用 `ros2 bag play /path/to/rosbag --start-offset 秒数` 从站稳后的静止段开始回放。偏移量按该包的录制时间计算，需在首次移动前留足初始化时间。包中已有 `/clock` 时直接回放该话题，节点使用 `use_sim_time:=true`。

处理完成后按 Ctrl+C 正常退出。Go2 和 MID-360 入口分别将地图保存到包内的 `PCD/map.pcd` 和 `PCD/mid360_map.pcd`。目录会自动创建。使用 `map_path:=文件名.pcd` 可以在该目录保存另一张地图，使用相同文件名会覆盖已有地图。

## 点云降采样

- `preprocess.point_filter_num`：默认 1；2 表示每两个点保留一个，可减少进入算法的点数和累积点云增长速度，不减少话题传输流量。Robosense 分支已启用此参数，过度抽点会影响配准。
- `odometry.map_save_leaf_size`：当前 0.10 米，0 关闭；调大可减少保存地图点数，仅在退出保存时生效，不降低运行期间累积内存。
- `odometry.save_pcd` 控制退出时是否保存地图。RViz 的 `Decay Time` 控制显示时长。

新电脑复制源码、lib、SDK 和 build.sh；建议不复制旧电脑的 build、install、log、附带库的 build 及 SDK/SDK_ENV，执行 build.sh 重新生成。原始 zip 仅用于比对。

运行验证：本机此前已用 `rosbag2_2026_11_25-15_31_21` 完整回放并保存地图。Robosense 转换器现按消息字段类型兼容 FLOAT32 和 UINT8 intensity，保留浮点强度，不改动坐标与时间戳处理。两种类型的强度值、坐标和时间戳已通过定向验证；修复后该包约 12 秒回放处理 107 帧，无 intensity 字段匹配告警，节点正常退出并保存地图。这不代表建图精度或另一台干净电脑的离线安装已验证。

依赖路径：gflags、glog、Ceres、g2o、Livox SDK 使用工作空间构建产物。g2o 按对照压缩包保留 stuff、core、solver_dense、solver_csparse、csparse_extension、types_sba 链接项；是否出现在最终 ELF 的 NEEDED 列表取决于链接器是否保留该依赖，不能用列表缺失代替源码及间接依赖核查。ROS 2、PCL、OpenCV、SuiteSparse 等仍为系统依赖。

build.sh 在构建完成后自动核查 Ceres/g2o 的链接路径及已安装程序、共享库和 g2o 库的动态依赖。附带库解析到当前工作空间以外或出现缺失库时会报错；实际解析路径见 `build/dependency_paths.log`。该核查对应构建时加载 install/setup.bash 的环境，后续改变 LD_LIBRARY_PATH 等环境设置仍可能影响运行时加载。
