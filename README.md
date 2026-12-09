# nav_ws · Go2 三维导航

面向 Unitree Go2 的 ROS 2 Humble 导航工作空间。机器人接收三维目标点，利用激光雷达和 IMU 估计位姿，在局部地形上规划路径，并将速度指令发送给底盘。同一套导航入口支持实物和 Gazebo 仿真，可在固定路线引导和直接给定终点两种方式下切换局部规划器。

## 系统概览

```mermaid
flowchart LR
    sensors[雷达与 IMU] --> loc[定位]
    loc -->|里程计| core[导航任务管理]
    loc -->|配准点云与位姿| local[局部规划器]
    sensors -->|按需使用原始点云| local
    goal[RViz 三维目标] --> core
    core -->|局部目标| local
    core --> route[可选固定路线]
    route --> local
    local -->|几何路径或 B 样条| control[跟踪控制器]
    control -->|经导航核心仲裁| cmd[/cmd_vel/]
```

| 模块 | 可选实现 |
| --- | --- |
| 建图 | CT-LIO、LIGO、FAST-LIO2，分别在独立工作空间构建 |
| 定位 | Super-LIO、FAST-LIO2、Elevator-LIO 支持有图和无图入口；SuperOdom 提供无图里程计 |
| 规划 | SCAN、EGO-2D、EGO-3D、ART、CMU；可选 `fixed_route_planner` 提供参考路线 |
| 控制 | 五个局部规划器统一使用 `pid_go2_controller` |

## 安装与构建

以下命令假设工作空间位于 `~/nav_ws`，已安装 ROS 2 Humble、Gazebo Fortress、ROS–Gazebo 桥接及所选算法的依赖。Go2 默认步态控制还需 Python 能导入 `torch`。

```bash
cd ~/nav_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

建图和定位各自维护依赖。首次使用下面示例中的 Super-LIO 时，在单独终端构建：

```bash
cd ~/nav_ws/src/nav_localization/super_lio
source /opt/ros/humble/setup.bash
./build.sh
```

## 快速开始

**终端一｜启动 Go2 仿真和导航。** 默认加载 500 根障碍柱的场景；首次体验可显式选择较稀疏的 100 柱场景。

```bash
cd ~/nav_ws
source install/setup.bash
ros2 launch nav_core nav_core_sim_go2.launch.py \
  world:="$(ros2 pkg prefix --share obstacles_world)/worlds/100.world"
```

**终端二｜启动 Super-LIO 无图定位。** 保持机器人静止，等待初始化完成。

```bash
cd ~/nav_ws/src/nav_localization/super_lio
source /opt/ros/humble/setup.bash
source install/local_setup.bash
ros2 launch super_lio go2_odom_nomap.launch.py use_sim_time:=true rviz:=false
```

**在 RViz 中发送目标。** 将 Fixed Frame 设为定位输出的全局参考系（默认 `map`）。收到有效定位后，选择 **3D Nav Goal**（快捷键 **G**），左键拖动设置目标位置和朝向。工具的 **Height** 填写目标处机身在该参考系中的高度。松开左键后，导航开始执行。

## 场景与运行方式

| 用途 | 入口与操作 |
| --- | --- |
| 密集障碍 | 在上面的仿真命令中切换 `100.world`、`300.world` 或 `500.world`。[场景文件](src/nav_simulation/sim_worlds/obstacles/worlds) |
| 多楼层 | 使用 `floor_world` 包中的 `worlds/floor.world`，设置出生位姿 `x:=-5.3 y:=6.5 z:=0.40 yaw:=-1.5708`。[楼层场景](src/nav_simulation/sim_worlds/floor/worlds) |
| 有图定位 | 终端二改用 `go2_odom.launch.py`，通过 `map:=<PCD绝对路径>` 选择与场景对应的地图，在 RViz 用 **2D Pose Estimate** 给出初始位置和朝向。[配套地图](src/nav_resource/3D) |
| 遥控建图 | 仿真入口添加 `mode:=mapping`，在单独终端启动对应入口，CT-LIO 用 `run_go2.launch.py`，FAST-LIO2 和 LIGO 用 `mapping_go2.launch.py`。[建图工作空间](src/nav_mapping) |
| 实物导航 | 启动传感器驱动与定位，核对坐标系、外参和底盘速度话题，然后运行 `ros2 launch nav_core nav_core.launch.py use_sim_time:=false`。 |

## 配置与接口

在 [nav_core.yaml](src/nav_core/config/nav_core.yaml) 选择模块并配置外部接口。默认组合为直接给定终点、SCAN 局部规划和公共 PID 控制器。SCAN 内部完成 B 样条优化，框架级 `plan_optimizer` 默认关闭。

| 要修改的内容 | 配置位置 |
| --- | --- |
| 全局路线、局部规划器和控制器 | `global_planner`、`local_planner`、`controller` |
| 定位 IMU 到机器人本体的外参 | `odom_robo` 中的父子坐标系、平移和 RPY；本体参考系在 `child_frame_id` 填一次 |
| 定位输出 | `global_frame`、`localization_odom_topic`、`cloud_topic`、`sensor_pose_topic`、`cloud_is_world` |
| 原始雷达 | `raw_cloud_topic`、`lidar_frame` |
| 原始 IMU | `imu_topic`、`imu_frame` |
| 暂停输入 | `pause_topic`，默认 `/pause`，类型 `std_msgs/msg/Bool` |
| 导航急停输入 | `emergency_stop_topic`，默认 `/emergency_stop`，类型 `std_msgs/msg/Bool` |
| 底盘速度指令 | `cmd_vel_topic`，默认 `/cmd_vel` |

导航链路为 `/goal_pose → /nav/global_goal → /global_plan → /local_plan → /opt_plan → 控制器 → /cmd_vel`。关闭全局规划时，`/global_plan` 只含请求中的目标位姿，五个局部规划器都直接从该消息读取目标位姿。关闭局部规划时，全局路线直接进入 `/local_plan`；全局和局部都关闭时，框架用当前位姿和目标生成直达线段，此组合没有避障能力。关闭优化时，`/local_plan` 原样进入 `/opt_plan`。

暂停初始为 `false`。向 `/pause` 发布 `true` 会立即发出零速度并保持当前任务。RViz 保留目标标记和最近的有效路径，发布 `false` 后可沿当前任务继续。原有 `/nav/pause` 服务与此话题执行同一操作。暂停与急停同时生效时优先显示急停状态，解除其中一项仍受另一项约束。

导航急停初始为 `false`。向 `/emergency_stop` 发布 `true` 后，框架立即向底盘发布零速度，取消当前任务，并在急停期间持续输出零速度。发布 `false` 后须重新下发目标。使用默认话题时可执行：

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool '{data: false}'
```

有图定位使用先验地图坐标，无图定位使用本次初始化建立的参考系。即便两者都叫 `map`，给定同一物理目标时也要按各自参考系填写坐标。传感器驱动和独立定位节点的输入话题在各自的配置中设置。

## 致谢与许可

局部规划接入了 SCAN-Planner、EGO-Planner 的二维与三维派生实现、ArtPlanner 和 CMU 局部规划器。各实现采用的上游分支、对应论文和移植范围见[算法与论文索引](agent_assets/algorithms.md)。Go2 仿真步态策略来自 [rl_sar](https://github.com/fan-ziqi/rl_sar)。

框架新增代码 © 2026 Yiliang Zhou。各包的授权以包内许可证为准，第三方算法与模型沿用原项目授权。[导航核心许可证](src/nav_core/LICENSE)
