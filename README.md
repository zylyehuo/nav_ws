# nav_ws · ROS 2 移动机器人导航框架

nav_ws 将全局规划、局部规划、轨迹优化和跟踪控制组织在同一条导航链路中。可以在同一场景切换规划器，沿用相同的定位输入和控制器，比较机器人如何到达目标。仓库提供 Unitree Go2 的 Gazebo 示例，机器人坐标系、传感器话题和底盘速度接口可在配置中设置。

## 导航流程

```mermaid
flowchart TD
    goal["导航目标 · /goal_pose"] --> task["任务管理"]
    task -->|/nav/global_goal| globalStage["全局规划"]
    globalStage -->|/global_plan| localStage["局部规划"]
    localStage -->|/local_plan| opt["轨迹优化"]
    opt -->|/opt_plan| ctrl["跟踪控制"]
    ctrl -->|/controller/cmd_vel| output["导航状态机"]
    output -->|/cmd_vel| robot["机器人"]
```

RViz 下发的目标先进入全局规划阶段。启用固定路线规划器时，局部规划接收全局路线。设置 `global_planner: false` 时，全局阶段仍发布 `/global_plan`，其中只包含请求的目标位姿。

设置 `local_planner: false` 时，局部阶段将 `/global_plan` 原样发布到 `/local_plan`。全局和局部规划均关闭时，这两个话题都只含请求的目标位姿。设置 `plan_optimizer: false` 时，优化阶段将 `/local_plan` 原样发布到 `/opt_plan`，供控制器跟踪。

## 已接入模块

| 模块 | 实现 |
| --- | --- |
| 全局规划 | [fixed_route_planner](src/nav_planning/global_planner/fixed_route_planner) |
| 局部规划 | [SCAN-Planner](src/nav_planning/local_planner/scan_planner_go2)、[EGO-Planner-2D](src/nav_planning/local_planner/ego_planner_2d_go2)、[EGO-Planner-3D](src/nav_planning/local_planner/ego_planner_3d_go2)、[ART-Planner](src/nav_planning/local_planner/art_planner_go2)、[CMU-Planner](src/nav_planning/local_planner/cmu_planner_go2) |
| 跟踪控制 | [pid_go2_controller](src/nav_control/pid/pid_go2_controller) |
| 定位 | [Super-LIO](src/nav_localization/super_lio)、[FAST-LIO2](src/nav_localization/fast_lio2)、[Elevator-LIO](src/nav_localization/elevator_lio)、[SuperOdom](src/nav_localization/superodom) |
| 独立建图 | [CT-LIO](src/nav_mapping/ct_lio)、[LIGO](src/nav_mapping/ligo)、[FAST-LIO2](src/nav_mapping/fast_lio2) |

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

## 快速开始 · Go2 仿真示例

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
| 有图定位 | 终端二改用 `go2_odom.launch.py`，通过 `map:=/path/to/map.pcd` 选择与场景对应的地图，在 RViz 用 **2D Pose Estimate** 给出初始位置和朝向。先验 PCD 需自行准备。 |
| 遥控建图 | 仿真入口添加 `mode:=mapping`，在单独终端启动对应入口，CT-LIO 用 `run_go2.launch.py`，FAST-LIO2 和 LIGO 用 `mapping_go2.launch.py`。[建图工作空间](src/nav_mapping) |
| 实物导航 | 启动传感器驱动与定位，核对坐标系、外参和底盘速度话题，然后运行 `ros2 launch nav_core nav_core.launch.py use_sim_time:=false`。 |

## 配置与运行控制

默认示例使用单点全局计划、SCAN-Planner 和 `pid_go2_controller`。切换算法时修改 `global_planner`、`local_planner`、`plan_optimizer` 和 `controller`。接入机器人时，在 `odom_robo` 配置定位 IMU 到本体的外参，在 `interfaces` 指定定位、传感器和速度话题。[框架配置](src/nav_core/config/nav_core.yaml)

| 操作 | 置为 `true` | 恢复 `false` |
| --- | --- | --- |
| 暂停 `/pause` | 输出零速度，保留任务、目标和最近的有效路径 | 继续当前任务 |
| 急停 `/emergency_stop` | 输出零速度并取消任务 | 等待新目标 |

两个话题均为 `std_msgs/msg/Bool`，初始值均为 `false`。

## 致谢与许可

感谢各定位、建图和规划项目的开源贡献。Go2 仿真使用了 rl_sar 的步态策略。各算法、模型及第三方依赖的许可见对应软件包。[rl_sar](https://github.com/fan-ziqi/rl_sar)

框架新增代码 © 2026 Yiliang Zhou。[导航核心许可证](src/nav_core/LICENSE)
