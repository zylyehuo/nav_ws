> ROS2 Fork repo maintainer: [Ericsiii](https://github.com/Ericsii)

## Related Works and Extended Application

**SLAM:**

1. [ikd-Tree](https://github.com/hku-mars/ikd-Tree): A state-of-art dynamic KD-Tree for 3D kNN search.
2. [R2LIVE](https://github.com/hku-mars/r2live): A high-precision LiDAR-inertial-Vision fusion work using FAST-LIO as LiDAR-inertial front-end.
3. [LI_Init](https://github.com/hku-mars/LiDAR_IMU_Init): A robust, real-time LiDAR-IMU extrinsic initialization and synchronization package..
4. [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION): The integration of FAST-LIO with **Re-localization** function module.

**Control and Plan:**

1. [IKFOM](https://github.com/hku-mars/IKFoM): A Toolbox for fast and high-precision on-manifold Kalman filter.
2. [UAV Avoiding Dynamic Obstacles](https://github.com/hku-mars/dyn_small_obs_avoidance): One of the implementation of FAST-LIO in robot's planning.
3. [UGV Demo](https://www.youtube.com/watch?v=wikgrQbE6Cs): Model Predictive Control for Trajectory Tracking on Differentiable Manifolds.
4. [Bubble Planner](https://arxiv.org/abs/2202.12177): Planning High-speed Smooth Quadrotor Trajectories using Receding Corridors.

<!-- 10. [**FAST-LIVO**](https://github.com/hku-mars/FAST-LIVO): Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry. -->

## FAST-LIO
**FAST-LIO** (Fast LiDAR-Inertial Odometry) is a computationally efficient and robust LiDAR-inertial odometry package. It fuses LiDAR feature points with IMU data using a tightly-coupled iterated extended Kalman filter to allow robust navigation in fast-motion, noisy or cluttered environments where degeneration occurs. Our package address many key issues:
1. Fast iterated Kalman filter for odometry optimization;
2. Automaticaly initialized at most steady environments;
3. Parallel KD-Tree Search to decrease the computation;

## FAST-LIO 2.0 (2021-07-05 Update)
<!-- ![image](doc/real_experiment2.gif) -->
<!-- [![Watch the video](doc/real_exp_2.png)](https://youtu.be/2OvjGnxszf8) -->
<div align="left">
<img src="doc/real_experiment2.gif" width=49.6% />
<img src="doc/ulhkwh_fastlio.gif" width = 49.6% >
</div>

**Related video:**  [FAST-LIO2](https://youtu.be/2OvjGnxszf8),  [FAST-LIO1](https://youtu.be/iYCY6T79oNU)

**Pipeline:**
<div align="center">
<img src="doc/overview_fastlio2.svg" width=99% />
</div>

**New Features:**
1. Incremental mapping using [ikd-Tree](https://github.com/hku-mars/ikd-Tree), achieve faster speed and over 100Hz LiDAR rate.
2. Direct odometry (scan to map) on Raw LiDAR points (feature extraction can be disabled), achieving better accuracy.
3. Since no requirements for feature extraction, FAST-LIO2 can support many types of LiDAR including spinning (Velodyne, Ouster) and solid-state (Livox Avia, Horizon, MID-70) LiDARs, and can be easily extended to support more LiDARs.
4. Support external IMU.
5. Support ARM-based platforms including Khadas VIM3, Nivida TX2, Raspberry Pi 4B(8G RAM).

**Related papers**: 

[FAST-LIO2: Fast Direct LiDAR-inertial Odometry](doc/Fast_LIO_2.pdf)

[FAST-LIO: A Fast, Robust LiDAR-inertial Odometry Package by Tightly-Coupled Iterated Kalman Filter](https://arxiv.org/abs/2010.08196)

**Contributors**

[Wei Xu 徐威](https://github.com/XW-HKU)，[Yixi Cai 蔡逸熙](https://github.com/Ecstasy-EC)，[Dongjiao He 贺东娇](https://github.com/Joanna-HE)，[Fangcheng Zhu 朱方程](https://github.com/zfc-zfc)，[Jiarong Lin 林家荣](https://github.com/ziv-lin)，[Zheng Liu 刘政](https://github.com/Zale-Liu), [Borong Yuan](https://github.com/borongyuan)

<!-- <div align="center">
    <img src="doc/results/HKU_HW.png" width = 49% >
    <img src="doc/results/HKU_MB_001.png" width = 49% >
</div> -->

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
**Ubuntu >= 20.04**

The **default from apt** PCL and Eigen is enough for FAST-LIO to work normally.

ROS >= Foxy (Recommend to use ROS-Humble). [ROS Installation](https://docs.ros.org/en/humble/Installation.html)

### 1.2. **PCL && Eigen**
PCL    >= 1.8,   Follow [PCL Installation](https://pointclouds.org/downloads/#linux).

Eigen  >= 3.3.4, Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page).

### <span id="1.3">1.3. **livox_ros_driver2**</span>
Follow [livox_ros_driver2 Installation](https://github.com/Livox-SDK/livox_ros_driver2).

You can also use the one I modified [livox_ros_driver2](https://github.com/Ericsii/livox_ros_driver2/tree/feature/use-standard-unit)

*Remarks:*
- Since the FAST-LIO must support Livox serials LiDAR firstly, so the **livox_ros_driver** must be installed and **sourced** before run any FAST-LIO launch file.
- How to source? The easiest way is add the line ``` source $Licox_ros_driver_dir$/devel/setup.bash ``` to the end of file ``` ~/.bashrc ```, where ``` $Licox_ros_driver_dir$ ``` is the directory of the livox ros driver workspace (should be the ``` ws_livox ``` directory if you completely followed the livox official document).


## 2. Build
Clone the repository and colcon build:

```bash
    cd <ros2_ws>/src # cd into a ros2 workspace folder
    git clone https://github.com/Ericsii/FAST_LIO.git --recursive
    cd ..
    rosdep install --from-paths src --ignore-src -y
    colcon build --symlink-install
    . ./install/setup.bash # use setup.zsh if use zsh
```
- **Remember to source the livox_ros_driver before build (follow [1.3 livox_ros_driver](#1.3))**
- If you want to use a custom build of PCL, add the following line to ~/.bashrc
```export PCL_ROOT={CUSTOM_PCL_PATH}```
## 3. Directly run
Noted:

A. Please make sure the IMU and LiDAR are **Synchronized**, that's important.

B. The warning message "Failed to find match for field 'time'." means the timestamps of each LiDAR points are missed in the rosbag file. That is important for the forward propagation and backwark propagation.

C. We recommend to set the **extrinsic_est_en** to false if the extrinsic is give. As for the extrinsic initiallization, please refer to our recent work: [**Robust Real-time LiDAR-inertial Initialization**](https://github.com/hku-mars/LiDAR_IMU_Init).

### 3.1 Run use ros launch
Connect to your PC to Livox LiDAR by following  [Livox-ros-driver2 installation](https://github.com/Livox-SDK/livox_ros_driver2), then
```bash
cd <ros2_ws>
. install/setup.bash # use setup.zsh if use zsh
ros2 launch fast_lio mapping.launch.py config_file:=avia.yaml
```

Change `config_file` parameter to other yaml file under config directory as you need.

Launch livox ros driver. Use MID360 as an example.

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

- For livox serials, FAST-LIO only support the data collected by the ``` livox_lidar_msg.launch ``` since only its ``` livox_ros_driver2/CustomMsg ``` data structure produces the timestamp of each LiDAR point which is very important for the motion undistortion. ``` livox_lidar.launch ``` can not produce it right now.
- If you want to change the frame rate, please modify the **publish_freq** parameter in the [livox_lidar_msg.launch](https://github.com/Livox-SDK/livox_ros_driver/blob/master/livox_ros_driver2/launch/livox_lidar_msg.launch) of [Livox-ros-driver](https://github.com/Livox-SDK/livox_ros_driver2) before make the livox_ros_driver pakage.

### 3.2 For Livox serials with external IMU

mapping_avia.launch theratically supports mid-70, mid-40 or other livox serial LiDAR, but need to setup some parameters befor run:

Edit ``` config/avia.yaml ``` to set the below parameters:

1. LiDAR point cloud topic name: ``` lid_topic ```
2. IMU topic name: ``` imu_topic ```
3. Translational extrinsic: ``` extrinsic_T ```
4. Rotational extrinsic: ``` extrinsic_R ``` (only support rotation matrix)
- The extrinsic parameters in FAST-LIO is defined as the LiDAR's pose (position and rotation matrix) in IMU body frame (i.e. the IMU is the base frame). They can be found in the official manual.
- FAST-LIO produces a very simple software time sync for livox LiDAR, set parameter ```time_sync_en``` to ture to turn on. But turn on **ONLY IF external time synchronization is really not possible**, since the software time sync cannot make sure accuracy.

### 3.4 PCD file save

Set ``` pcd_save_enable ``` in launchfile to ``` 1 ```. All the scans (in global frame) will be accumulated and saved to the file ``` FAST_LIO/PCD/scans.pcd ``` after the FAST-LIO is terminated. ```pcl_viewer scans.pcd``` can visualize the point clouds.

*Tips for pcl_viewer:*
- change what to visualize/color by pressing keyboard 1,2,3,4,5 when pcl_viewer is running. 
```
    1 is all random
    2 is X values
    3 is Y values
    4 is Z values
    5 is intensity
```

### 3.5 丹东 RoboSense 32 线数据集（ROS 2）

适配数据：`/home/zzh/dataset/dandong/slam/rosbag2_2026_05_13-15_40_47_0.db3`。
记录时长约 739.4 秒，包含前、后两组雷达和 IMU。本配置使用**前雷达与前 IMU**，
不是双雷达融合；前后话题中的 `frame_id` 相同也不表示它们处于同一坐标系。

| 输入 | 话题 | 类型/频率 |
| --- | --- | --- |
| 前雷达 | `/rslidar_points_front` | `sensor_msgs/msg/PointCloud2`，约 10 Hz，7393 帧 |
| 前 IMU | `/imu/data/front` | `sensor_msgs/msg/Imu`，约 100 Hz，73913 条 |

点云字段为 `x/y/z/intensity: float32`、`ring: uint16`、`timestamp: float64`，
`ring` 范围为 0–31，每帧通常有 57600 个点（含 NaN 无效回波）。
`timestamp` 是绝对秒时间，单帧跨度约 0.1 秒，不能直接当作帧内偏移，
也不能用原来的 Livox、Velodyne 或无时间戳分支代替。

新增的 `lidar_type: 5` 分支按真实字段解码，以全帧最早的有效时间戳为起点，
先在双精度下相减，再将偏移转换成 FAST-LIO 使用的毫秒。
它过滤非有限值、盲区和越界线号，并对保留点按时间排序。
点时间必须位于 `header.stamp` 前后两个扫描周期内；若不足一半的点满足这个条件，
则丢弃整帧，避免不完整数据中的零值或异常时间破坏 IMU 同步。
同步队列也使用这个起点，避免 bag 中局部乱序、部分点早于 `header.stamp` 时产生负偏移，
或者把存储顺序中的最后一点误当作扫描结束时间。
该数据的单帧消息约 1.5 MB；专用配置启用 `common.lidar_qos_reliable: true`，
与 bag 的可靠发布 QoS 匹配，避免大消息在尽力传输下丢失。
其他配置仍默认使用原来的 SensorDataQoS。

编译后启动建图和 RViz（不播放 bag）：

```bash
cd /home/zzh/workspace/mapping/fastlio2_ws
colcon build --packages-select fast_lio
source install/setup.bash
ros2 launch fast_lio mapping_dandong.launch.py
```

该入口订阅前雷达与前 IMU，对 FAST-LIO 和 RViz 启用 `use_sim_time`。
**launch 不启动播放器，由你在另一个终端手动播放。** 回放命令需带 `--clock`，
为建图与 RViz 提供仿真时间：

```bash
# 终端 2，同样先 source install/setup.bash
ros2 bag play /home/zzh/dataset/dandong/slam/rosbag2_2026_05_13-15_40_47_0.db3 \
  --storage sqlite3 --clock 100 \
  --topics /rslidar_points_front /imu/data/front
```

无界面运行时给 launch 加 `rviz:=false`；降低回放速度时给 `ros2 bag play` 加
`--rate 0.5`。launch 已移除 `bag`、`rate`、`play_bag` 参数。
回放期间不需要启动 Livox 或 RoboSense 硬件驱动，并且只运行一个播放器。
两路回放会把不同进度的 IMU 和雷达消息交错送入滤波器，可能导致高度持续下降和点云分层。

丹东配置默认启用 `timing_log_enable: true`，每帧同步后打印一行耗时，例如：

```text
Frame processing time: 9.70 ms
```

数值仅作格式示例，单位为毫秒，包含该帧预处理、同步、IMU 去畸变、配准、地图更新及
里程计/点云发布的实际墙钟耗时。排队等待、独立的累计地图发布回调和本行日志输出不计入。
本数据约 10 Hz，1 倍回放每帧预算约 **100 ms**，2 倍回放约 **50 ms**。
关闭打印可将配置中的 `timing_log_enable` 改为 `false`，重新编译并启动；
无需开启 `runtime_pos_log_enable`。

输出为 `/Odometry`、`/path`、`/cloud_registered`、`/cloud_registered_body` 和 `/Laser_map`。
回放结束后算法保留运行，查看完地图再按 Ctrl+C。保存当前累计地图：

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

新建地图模式下每次保存分配从 1 开始递增的编号，并用编号和本机保存时间命名目录，
例如 `map_000001_20261201_143000`。
**续建／更新已有地图时沿用原地图编号**，将该编号的索引记录指向新的版本目录，
例如 `map_000001_20261201_150000_v2`，旧目录保留为历史版本。
上位机继续使用地图编号 1 查询索引，即可找到更新后的文件；同一秒内多次更新也不会覆盖历史文件。
默认总目录为源码功能包的 `PCD/maps/`，当前工作区对应
`/home/zzh/workspace/mapping/fastlio2_ws/src/fast_lio/PCD/maps/`，不受启动终端所在目录影响。

```text
PCD/maps/
├── maps.json                         # 全部地图的编号、名称和相对文件路径
├── map_000001_20261201_143000/
│   ├── output.pcd                    # 三维点云
│   ├── output.pcd.yaml               # 三维地图元数据
│   ├── output_2d.pgm                 # 二维地图图像
│   ├── output_2d.yaml                # 二维地图加载配置
│   ├── output_2d.state               # 二维续建状态
│   ├── mapping_config.yaml           # 保存时的 ROS 节点参数快照
│   └── map_info.json                 # 本次地图的索引记录（路径相对总目录）
└── map_000002_20261201_150000/
    └── ...
```

`maps.json` 首次保存时创建。新建地图追加记录并递增 `next_id`；
更新地图只替换原 `map_id` 对应的一条记录，不增加编号或索引条目数量。
`revision` 记录版本号，`created_at` 保留首次创建时间，更新时增加 `updated_at`。
已有的无 `revision` 索引按第 1 版兼容处理，重启续建仍保持同一个地图编号。
例如其 `maps` 数组中的记录含有 `map_id: 1`、
`map_name: "map_000001_20261201_143000"` 和
`map_3d: "map_000001_20261201_143000/output.pcd"`。
索引内的路径均相对地图总目录，可整体移动整个目录。
编号仅在当前总目录内唯一；换用一个空总目录会从 1 开始。

服务仍为 `/map_save`（`std_srvs/srv/Trigger`），成功时 `message` 返回 JSON，
包含该索引记录、绝对路径 `map_root` 和结果说明 `detail`。
将 `map_root` 与 `map_3d`、`map_2d_config` 等相对路径拼接即可定位对应文件。
三维、启用时的二维、参数快照全部写入成功后才更新索引；失败返回 `success=false`
及原因，已有地图和索引保持不变。索引损坏时拒绝保存，避免覆盖已有编号。

通过配置参数 `map_save.directory` 或 launch 参数 `map_directory` 指定总目录：
相对路径以功能包的 `PCD/` 为基准，绝对路径按指定位置使用。
该参数为空时，新建地图使用 `map_file_path` 父目录下的 `maps/`，
续建已登记的地图则自动使用该地图所属的索引目录；
`map_file_path` 的文件名用于新目录内的 PCD 命名，不再作为会被覆盖的最终文件。
`mapping_config.yaml` 是保存时节点参数快照；实际估计外参和重力保存在 `.pcd.yaml` 中。
非丹东配置若关闭二维建图，仅保存三维地图及配置，不生成或登记二维文件。
本版本通过服务保存地图，不依赖退出时自动保存。
旧的无编号 PCD 续建时，首次保存才分配编号，之后在同一续建会话内保存沿用此编号；
下次从已登记的版本目录续建可继续沿用编号。仅复制单个目录但遗漏 `maps.json` 时拒绝续建，
避免将已有编号静默改成新编号，应将地图总目录及索引一起保留。

**外参来源与限制：** bag 中没有 TF 或标定参数。当前 `R=I`、`T=[0,0,-0.15]` 米
沿用本机 `neu_map_2d_ws/src/fast_lio/config/rslidar32_truck.yaml` 中相同前端话题的配置，
不是由这份 bag 标定得到。使用前需确认传感器安装对应；有准确标定时修改 YAML 中的
`mapping.extrinsic_R/T`。这里的约定是 `p_imu = R * p_lidar + T`，不是车体安装高度。
默认关闭在线外参估计，时间偏移设为 0，不启用 Livox 的软件时间同步。
成功输出地图并不代表已验证外参精度或轨迹精度。

回归测试覆盖实际的 26 字节点布局、绝对时间转换、乱序、NaN、线号过滤、缺失字段，
以及异常时间戳、不完整帧丢弃后的恢复。IMU 测试还检查静止积分、空 IMU、
重复/倒退扫描与时间区间不匹配时的状态保护：

```bash
colcon test --packages-select fast_lio --ctest-args --output-on-failure
colcon test-result --test-result-base build/fast_lio --verbose
```

**点云叠层排查：** 默认 RViz 同时显示累计地图和最近 30 秒的注册点云。
如果 IMU/body 坐标系也在持续下降，应先检查实际输入，而非调整显示：

```bash
ros2 topic info /imu/data/front
ros2 topic info /rslidar_points_front
```

两个输入话题的 `Publisher count` 都应为 **1**。本机曾检测到自动与手动回放同时运行，
受控双路回放中 35 秒内出现 3367 次 IMU 时间倒退，Z 最低降至约 -13.4 千米。
遇到这种情况，要停止重复播放器，并重启 FAST-LIO 和剩下的回放，从头建立滤波状态与地图；
仅关闭一个播放器不能修复已经发散的状态。
代码现在会丢弃重复或倒退的输入时间戳，报告多个发布者，并检查 IMU 与扫描的时间区间。
没有有效 IMU 时会清空本次输出，避免把上一帧点云再次用于地图更新。
重新开始或循环回放 bag 也需要重启建图节点，清空输入队列不能代替滤波器和地图的重置。

为了判断看到的是扫描线、历史点云叠加，还是同一平面实际错位，可使用单帧显示配置：

```bash
ros2 launch fast_lio mapping_dandong.launch.py \
  rviz_cfg:=/home/zzh/workspace/mapping/fastlio2_ws/src/fast_lio/rviz/dandong_single_scan.rviz
```

该配置仅显示当前 `/cloud_registered` 点云，关闭 `CloudMap` 和 `CloudEffected`，
将 `Decay Time` 设为 0，点大小从 0.05 米改为 0.02 米。算法参数保持一致。
若要单独看累计地图，可在 RViz 关闭 `CloudRegistered`，仅打开 `CloudMap`。
显示设置只能帮助定位问题，不能修复几何错位。

本机回放中，开始 28 秒的位姿变化不足 1 厘米，原始单帧已经有明显的环状扫描线；
静止段侧视剖面未复现明显的地面双层。完整检查 7393 帧后，另发现录制时间约
167.5 秒处有 9 帧不完整点云，每帧 57600 点中只有 44 个时间戳与帧头一致。
未加保护时这批数据曾导致输出时间倒退约 34 秒；上述时间校验会丢弃这些异常帧。
该问题发生在回放中段，不能用来解释一开始就出现的现象。
回放脚本、原始点云对比图、时间审计和轨迹数据保存在工作区的
`diagnostics/dandong_layers/` 中。

### 3.6 基于保存位姿的点面重定位与续建

流程为“加载旧地图及保存位姿 → 获取当前静止雷达/IMU 数据 → 点面配准 → 验证通过后续建”。
每次 `/map_save` 将最后一个有效建图帧的 **body/IMU 在 map 中的完整位姿**
写入同目录的 `*.pcd.yaml`：`saved_pose` 包含位置、四元数、坐标系和传感器时间。
位姿和该帧的外参、重力同时记录，跳过的扫描不会覆盖这一快照。
历史时间只表示保存时刻，不伪装成当前定位时间；初始化使用当前 IMU 和扫描时间，
重新估计静止陀螺零偏，速度置零，不恢复上次速度或零偏。

**首次建图、保存：**

```bash
ros2 launch fast_lio mapping_dandong.launch.py
# 启动传感器或手动播放 bag，完成建图后：
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

三维地图及元数据必须一同保存：`output.pcd` 是 `map` 中的全局体素点云；
`output.pcd.yaml` 保存外参、重力、体素大小、PCD 校验值和保存位姿。
它不是 ROS 参数文件，参数快照另存为 `mapping_config.yaml`。
地图累积不依赖 `/Laser_map` 发布，滑动局部 ikd-tree 删除的远处点仍保留在全局存档中。

**在保存位置附近停车，启动续建：**

```bash
source install/setup.bash
ros2 launch fast_lio mapping_dandong_resume.launch.py
# 按上位机提供的地图编号读取 maps.json 中的当前版本：
ros2 launch fast_lio mapping_dandong_resume.launch.py map_id:=1 map_directory:=/path/to/maps
# 实车使用系统时间：
# ros2 launch fast_lio mapping_dandong_resume.launch.py use_sim_time:=false
```

默认读取地图总目录 `maps.json` 中编号最大的地图；无索引时尝试旧 `PCD/output.pcd`。
`map_id` 对应节点参数 `resume.map_id`，范围为 0～4294967295；0 表示默认目标，
非零编号必须存在于指定目录的 `maps.json`，不会回退到另一张地图。
编号对应最新保存版本，即使它不是索引中最大的编号也会正确选择。
可通过 `map_path` 指定历史地图目录中的 PCD 绝对路径，通过 `map_directory` 指定总目录。
同时设置非零 `map_id` 和 `map_path` 时，路径必须属于该目录中的同一地图编号。
已登记地图自动使用其所属索引目录，显式指定的目录必须与原目录一致。
成功续建后 `/map_save` **继续沿用原地图编号**，索引指向新版本目录，历史目录保留；
默认文件名为 `output_update.pcd`，可用 `save_map_path` 更改。

只支持保存位姿初始化，**不订阅 `/relocalization_pose`，不提供外部位姿回退入口**。
旧地图没有 `saved_pose` 时返回失败，说明缺少保存位姿；需要使用当前版本重新建图并保存。
地图损坏、PCD 校验不符或外参与配置不同则启动失败，避免使用不对应的地图和配置。

启动后自动尝试一次重定位。丹东 launch 默认使用仿真时间，bag 需要发布 `/clock`；
启动传感器/播放 bag 仍由使用者控制，每个输入话题只保留一个发布者。
初始化要求实际停车，并等待默认约 1 秒连续稳定 IMU 数据；暂停播放不能把运动数据变成静止数据。
IMU 检查不能判断匀速直线运动，因此匹配完成前必须保持停车。

配准复用 FAST-LIO 的 ikd-tree 邻点搜索、原 `esti_plane` 平面拟合和点面残差/雅可比关系，
在独立位姿变量上迭代优化，不提前改写滤波器、三维地图或二维地图。
默认最多 20 次迭代，至少 50 个有效点面对应、对应率不低于 30%、点面 RMSE 不超过 0.15 m，
并检查收敛、几何退化、重力一致性和相对初值的修正量。
默认修正上限为平移 1 m、旋转 15°；邻点搜索距离为 0.5 m，因此修正上限不代表保证捕获范围。
这属于保存位置附近的局部重定位，不能保证从地图任意位置找回，也不能完全排除重复场景误匹配。
阈值在 `config/dandong_rslidar32.yaml` 的 `resume` 段。

**获取布尔结果和失败原因：**

```bash
ros2 service call /relocalization_result std_srvs/srv/Trigger '{}'
# 等待当前尝试的最终结果；已经失败时，重新从保存位姿发起一次尝试：
ros2 service call /relocalize std_srvs/srv/Trigger '{}'
```

- `/relocalization_result` 立即查询：只有成功完成才返回 `success: true`。
- `/relocalize` 返回本次实际匹配结果。响应延后到匹配结束或超时，等待时传感器回调仍正常处理；
  同时只允许一个等待结果的调用。已成功时直接返回成功，不重复初始化滤波器。
- `message` 为 JSON，`state` 区分 `waiting`、`matching`、`succeeded`、`failed`、`disabled`；
  `detail` 给出具体原因，另含 `source`、`map_id`、对应率、RMSE、对应点数和迭代次数。
  `waiting` 的 `success: false` 只表示尚未成功，应结合 `state` 判断。
- 默认超时为 30 秒**墙钟时间**，无传感器数据或仿真时钟暂停也会超时，可配置 `resume.timeout`。
  节点启动很久后才播放数据时，可调用 `/relocalize` 重试。

失败保持等待状态，不发布续建里程计、不插入新地图点，`/map_save` 拒绝保存。
匹配成功输出 `Relocalization accepted`，按优化后的位姿初始化滤波器，下一扫描开始正常续建。
进入续建后重新定位需要重启节点。

```bash
ros2 topic echo /relocalization_status --qos-durability transient_local
ros2 topic echo /mapping_status --qos-durability transient_local
```

`/relocalization_status` 是保留最新状态的 JSON 字符串话题；等待阶段的最新细节可用查询服务获取。
`/mapping_status` 兼容原有的 `waiting_for_relocalization` / `mapping`。
上位机调试层通过 `ros2 launch` 管理首次建图和二次建图：`START_MAPPING` 启动
`mapping_dandong.launch.py`，`UPDATE_MAP` 启动 `mapping_dandong_resume.launch.py`
并传入 `map_id`。fast_lio 根据编号读取索引、地图和保存位姿，自动进行重定位；
上位机等待启动会话的实际状态，匹配成功才将 `executed` 设为 true，失败原因写入 `message`。
上位机不发布初始化位姿，也不通过重定位服务触发启动。
两个 launch 均支持 `use_sim_time`；上位机实车模式使用 false，手动 bag 回放使用 true。
`mapping_status_topic` 和 `relocalization_status_topic` 可为每次 launch 设置独立状态话题，
默认仍为 `/mapping_status` 和 `/relocalization_status`，避免上一会话的保留状态被当作本次结果。

**验证：** 元数据单测覆盖完整位姿往返、旧文件和损坏字段；点面配准单测覆盖初值偏差恢复、
非零外参、退化场景、匹配失败和地图不变。可在独立 ROS domain 执行数据回放检查：

```bash
ROS_DOMAIN_ID=127 ROS_LOCALHOST_ONLY=1 \
  python3 src/fast_lio/test/replay_saved_pose.py --output /tmp/saved_pose_check
ROS_DOMAIN_ID=127 ROS_LOCALHOST_ONLY=1 \
  python3 src/fast_lio/test/replay_resume_mapping.py --output /tmp/resume_mapping_check
```

测试脚本会启动并清理自己的回放和建图进程，输出目录必须尚不存在。
正式 launch 不自动播放 bag。

### 3.7 重力方向薄层二维建图

丹东配置默认同时生成二维地图。使用去畸变后的当前帧点云和 FAST-LIO
该帧更新完成的完整位姿，不额外运行 Cartographer 或二维配准。

截取高度的定义为 `h = (-g / |g|) · (p_world - lidar_origin_world)`。
`lidar_origin_world` 包含 LiDAR 到 IMU 的外参平移。
因此薄层中心会随当前雷达升降，不是截取固定世界坐标的 Z 范围，也不是雷达自身的倾斜 Z 轴。
先按 `mapping_2d.body_box` 剔除车体包络内的点（包含边界），再经过高度与水平距离筛选、
独立降采样，每个方位角分箱取最近的有效回波。包络定义在 `body`（IMU）坐标系中，
程序用当前 LiDAR→IMU 外参转换点坐标；此过滤作用于二维栅格输入及两个薄层点云话题。

回波终点增加占据证据，雷达到终点之间增加空闲证据。同一帧内射线对每个栅格最多更新一次，
命中优先。射线更新完成后，将以**当前雷达位置**为中心、`min_range` 为半径的水平圆内
栅格直接设为空闲（以栅格中心判断，默认半径 0.3 米），覆盖原有未知或占据状态；
即使本帧的薄层点全部被过滤，也会清空这个圆。车辆驶离后，后续有效回波仍可更新这些格子。
圆外没有有效回波的方向保持原状态。包络用于去点，自动清空范围由 `min_range` 单独控制。

二维坐标系 `map_2d` 在首次有效帧确定：Z 轴朝重力反方向，X 轴为 `map`
的 X 轴在水平面上的投影，原点为当时的雷达中心。之后保持不变，发布
`map → map_2d` 静态 TF；续建时从状态文件恢复同一个坐标系。
点云截取仍使用当前雷达中心和当前估计重力。

**启动和查看：**

```bash
source install/setup.bash
ros2 launch fast_lio mapping_dandong.launch.py
# 二次建图仍使用 mapping_dandong_resume.launch.py
```

两个 launch 都由你手动播放数据。可用 `rviz_cfg` 选择 `rviz/dandong_2d.rviz`：
`Map2D` 为栅格，黑色占据、白色空闲、灰色未知；`Slice2D` 为紫色当前帧投影点。
可勾选 `Slice3D` 或 `Map3D` 检查三维结果。
也可传 `rviz_cfg:=/绝对路径/原配置.rviz` 使用其他 RViz 配置。

| 话题 | 内容 | 坐标系 |
| --- | --- | --- |
| `/map_2d` | `nav_msgs/OccupancyGrid`，1 Hz；占据 100、空闲 0、未知 -1；transient local | `map_2d` |
| `/cloud_slice` | 筛选及降采样后的真实三维薄层点云，每帧发布 | `map` |
| `/cloud_slice_2d` | 相同点投到固定水平面的结果，Z=0，每帧发布 | `map_2d` |
| `/body_box` | `visualization_msgs/Marker`，青色三维包络线框；transient local | `body` |

`fastlio.rviz` 和 `dandong_2d.rviz` 均已添加 `BodyBox` 显示项，线框采用去点时相同的
`body_box.min/max`，随车辆位姿移动。开始输出 `body` 的 TF 后，在地图坐标系下即可看到。
使用其他 RViz 配置时，添加 `Marker`，话题选择 `/body_box`，Durability 选择 `Transient Local`。
关闭 `body_box.enabled` 或二维建图时会发布删除标记。修改包络参数仍需重新编译配置并重启节点。

在 `config/dandong_rslidar32.yaml` 的 `mapping_2d` 中调整参数：

```yaml
mapping_2d:
  enabled: true
  min_height: -0.2            # 相对当前雷达中心，米
  max_height: 0.2
  min_range: 0.3              # 剔除近距离点，同时强制清空雷达周围该半径内的栅格，米
  max_range: 15.0
  voxel_size: 0.1             # 二维输入独立降采样，米
  resolution: 0.05           # 栅格大小，米
  angle_resolution_deg: 0.5  # 每个角度分箱保留最近回波
  max_cells: 16000000        # 累计矩形栅格的最大单元数
  body_box:
    enabled: true
    min: [-0.5, -0.5, -0.5]  # body/IMU 坐标系下的 [x_min, y_min, z_min]，米
    max: [0.5, 0.5, 0.5]     # [x_max, y_max, z_max]，米
```

想要更薄可先试 `min_height: -0.1`、`max_height: 0.1`；若远处缓坡进入薄层，
同时减小 `max_range`。这是启动参数，修改源码配置后重新编译并重启生效。
包络默认是 XYZ 各 ±0.5 米的示例范围，应按实际安装位置和车体尺寸修改；六个值均需有限，
且各轴 `min < max`。`body_box.enabled: false` 关闭包络去点，`min_range: 0.0` 关闭圆形清空。
`preprocess.blind` 是前端三维点云的球形盲区过滤，和这里二维栅格的清空半径独立。

首次在新地图上调参；恢复已有二维状态时需保持高度、距离、降采样、分辨率、角度分箱及
已启用包络的参数一致。旧二维状态不含包络配置时按包络关闭处理；启用包络或将旧的
`min_range: 0.5` 改为 `0.3` 后，应先用首次建图入口生成新二维状态，否则参数检查会拒绝恢复。
二维内部累计概率，输出以 0.65/0.35 阈值分成占据/空闲/未知。
栅格随覆盖区域扩展，达到 `max_cells` 时跳过超出范围的二维更新并限频提示。
`enabled: false` 可关闭此功能；其他非丹东配置默认关闭。

**保存与续建：**

```bash
ros2 service call /map_save std_srvs/srv/Trigger '{}'
```

首次建图默认在功能包的 `PCD/maps/map_<编号>_<时间>/` 中保存：

- `output.pcd`、`output.pcd.yaml`：原有三维地图及其元数据。
- `output_2d.pgm`、`output_2d.yaml`：二维地图图像与地图加载配置。
- `output_2d.state`：完整概率栅格、固定水平坐标系、参数和校验值，用于继续累计二维地图。
- `mapping_config.yaml`、`map_info.json`：节点参数快照和本次地图索引记录。

续建默认读取索引中的最新 PCD 及同目录同前缀的二维状态。等待重定位时即可查看旧二维地图，
接受有效重定位位姿之后才插入新观测。保存更新地图时沿用原编号，在新的版本目录中写入
`output_update.pcd`、`output_update.pcd.yaml` 和 `output_update_2d.{pgm,yaml,state}`。
这些文件一起保留；仅有 PGM/YAML 无法恢复完整概率证据。
旧 PCD 没有 `.state` 时，会提示并仅用续建后新观测生成二维图，不从旧点云推测空闲区域。
二维状态与 PCD 内容或二维参数不匹配时拒绝恢复。
保存服务只有在所需文件全部成功后才登记编号；失败时不发布不完整地图目录或索引记录。

图像使用三值格式：黑 0、白 254、未知 128；未知灰度位于配置的两个概率阈值之间。
格式依据 [Nav2 Humble 地图读写实现](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_io.cpp)。
单独用地图服务加载时，将它的 `frame_id` 配成 `map_2d`；YAML 的原点属于这个固定水平坐标系。
当前只添加地图生成与续建，没有在 launch 中启动导航栈。

每帧的 `Frame processing time` 已包含二维插入和薄层点云发布；1 Hz 全图发布与手动磁盘保存
是单独的回调，不包含在这个数值内。短段回放测试脚本 `test/replay_resume_mapping.py`
也检查二维话题、薄层高度、包络剔除、`min_range` 圆内空闲、静态 TF、保存文件以及
重定位前恢复旧二维图。运行该回放测试前先停止正常建图节点：独立 ROS domain 隔离话题，
但当前程序的调试日志仍写入同一个功能包 `Log/` 目录。

## 4. Rosbag Example
### 4.1 Livox Avia Rosbag
<div align="left">
<img src="doc/results/HKU_LG_Indoor.png" width=47% />
<img src="doc/results/HKU_MB_002.png" width = 51% >

Files: Can be downloaded from [google drive](https://drive.google.com/drive/folders/1CGYEJ9-wWjr8INyan6q1BZz_5VtGB-fP?usp=sharing)**!!!This ros1 bag should be convert to ros2!!!**

Run:
```bash
ros2 launch fast_lio mapping.launch.py config_path:=<path_to_your_config_file>
ros2 bag play <your_bag_dir>

```

### 4.2 Velodyne HDL-32E Rosbag

**NCLT Dataset**: Original bin file can be found [here](http://robots.engin.umich.edu/nclt/).

We produce [Rosbag Files](https://drive.google.com/drive/folders/1VBK5idI1oyW0GC_I_Hxh63aqam3nocNK?usp=sharing) and [a python script](https://drive.google.com/file/d/1leh7DxbHx29DyS1NJkvEfeNJoccxH7XM/view) to generate Rosbag files: ```python3 sensordata_to_rosbag_fastlio.py bin_file_dir bag_name.bag```**!!!This ros1 bag should be convert to ros2!!!** To convert ros1 bag to ros2 bag, please follow the documentation [Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)
    
Run:
```
roslaunch fast_lio mapping_velodyne.launch
rosbag play YOUR_DOWNLOADED.bag
```

## 5.Implementation on UAV
In order to validate the robustness and computational efficiency of FAST-LIO in actual mobile robots, we build a small-scale quadrotor which can carry a Livox Avia LiDAR with 70 degree FoV and a DJI Manifold 2-C onboard computer with a 1.8 GHz Intel i7-8550U CPU and 8 G RAM, as shown in below.

The main structure of this UAV is 3d printed (Aluminum or PLA), the .stl file will be open-sourced in the future.

<div align="center">
    <img src="doc/uav01.jpg" width=40.5% >
    <img src="doc/uav_system.png" width=57% >
</div>

## 6.Acknowledgments

Thanks for LOAM(J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time), [Livox_Mapping](https://github.com/Livox-SDK/livox_mapping), [LINS](https://github.com/ChaoqinRobotics/LINS---LiDAR-inertial-SLAM) and [Loam_Livox](https://github.com/hku-mars/loam_livox).
