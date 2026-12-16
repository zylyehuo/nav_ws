# 导航框架

nav_ws 是一个模块化的 ROS 2 机器人导航框架。全局规划、局部规划、路径或轨迹优化和跟踪控制通过统一接口传递目标、计划和速度指令。各阶段的实现可分别通过配置选择。接入新的机器人或仿真平台时，可按平台的坐标系和话题连接定位、传感器与运动控制接口。

## 节点与话题

![导航架构图：RViz 目标经任务管理、全局规划、局部规划、路径或轨迹优化、跟踪控制和速度指令输出，最终到达机器人](assets/navigation-framework.svg)

实线表示目标、计划和速度指令的传递方向。绿色框对应可配置的算法阶段，两个蓝色框属于同一个 `task_manager` 节点。它接收目标，也决定何时向机器人发送速度指令。任务允许运动、定位有效且控制指令新鲜时，它将指令发到 `/cmd_vel`，其余时间发送零速度。

虚线表示观测和开关输入，图中标注的是默认话题名。任务管理器可通过 `/nav/odom` 获取机身位姿。局部规划器和跟踪控制器按需使用机身里程计。局部规划器也可订阅配准点云 `/lio/cloud_world` 和对应的传感器位姿 `/lio/cloud_odom`。

全局规划、局部规划和优化阶段通过 `NavPlan` 传递计划。计划可以是路径，也可以是轨迹，跟踪控制器接收最终可执行的 `/opt_plan`。[计划消息定义](src/nav_msg/nav_interfaces/msg/NavPlan.msg)

模块设为 `false` 时仍经过对应阶段。全局规划关闭时，`/global_plan` 只含请求的目标位姿。局部规划关闭时，将 `/global_plan` 原样转发到 `/local_plan`。优化关闭时，将 `/local_plan` 原样转发到 `/opt_plan`。

### 任务状态机

![任务状态转换图。箭头表示触发条件和下一状态，包括定位就绪、接收目标、重规划、受阻、完成、取消、暂停和急停](assets/navigation-states.svg)

到达（`SUCCEEDED`）或失败（`FAILED`）后，任务管理器保留该结果。收到新的有效目标时，它分配新的任务编号，回到同一个规划状态（`PLANNING`），计划可执行后进入 `ACTIVE`。

暂停时保留任务，解除后显示任务当时的状态。规划器报告紧急停车时也保留任务，外部 `/emergency_stop` 则清除任务。可用 `ros2 topic echo /nav/state` 查看对外状态。

机器人停稳 0.5 秒且机身位置与目标的距离小于 `goal_tolerance` 时，任务成功。路径或轨迹执行结束后，若机器人停稳时与目标的距离仍大于或等于该容差，任务管理器输出零速度，并将当前任务记为 `FAILED`。

## 工作空间模块

| 目录 | 作用 |
| --- | --- |
| [nav_core](src/nav_core) | 读取框架配置并启动所选节点。任务管理器接收目标、转发计划，在暂停或急停时控制最终速度输出。 |
| [nav_localization](src/nav_localization) | 根据传感器数据估计机器人位姿，为导航提供定位里程计和配准点云。 |
| [nav_mapping](src/nav_mapping) | 运行建图算法，将雷达和 IMU 数据建成点云地图，供后续有图定位使用。 |
| [nav_perception](src/nav_perception) | 为独立感知模块预留。 |
| [nav_planning](src/nav_planning) | 全局规划器根据目标生成 `/global_plan`，局部规划器结合机器人状态与环境观测生成 `/local_plan`。 |
| [nav_optimizer](src/nav_optimizer) | 为独立的路径或轨迹优化器预留。默认由 `nav_core` 将局部计划原样转发到 `/opt_plan`。 |
| [nav_control](src/nav_control) | 跟踪 `/opt_plan`，结合机身里程计计算速度指令，经 `/controller/cmd_vel` 交给任务管理器。 |
| [nav_msg](src/nav_msg) | 定义导航节点交换的 ROS 2 消息，包括目标、计划、任务状态和停止通知。 |
| [nav_simulation](src/nav_simulation) | 存放机器人仿真模型、运动控制组件和测试场景。 |
| [nav_resource](src/nav_resource) | 提供存放和安装二维、三维地图资源的目录。 |
| [nav_utils](src/nav_utils) | 提供参考路径和 B 样条工具，以及用于发送目标和显示配置的 RViz 插件。 |

## 已接入算法

| 模块 | 实现 |
| --- | --- |
| 全局规划 | [fixed_route_planner](src/nav_planning/global_planner/fixed_route_planner) |
| 局部规划 | [SCAN-Planner](src/nav_planning/local_planner/scan_planner_go2)、[EGO-Planner-2D](src/nav_planning/local_planner/ego_planner_2d_go2)、[EGO-Planner-3D](src/nav_planning/local_planner/ego_planner_3d_go2)、[ART-Planner](src/nav_planning/local_planner/art_planner_go2)、[CMU-Planner](src/nav_planning/local_planner/cmu_planner_go2) |
| 跟踪控制 | [pid_go2_controller](src/nav_control/pid/pid_go2_controller) |
| 定位 | [Super-LIO](src/nav_localization/super_lio)、[FAST-LIO2](src/nav_localization/fast_lio2)、[Elevator-LIO](src/nav_localization/elevator_lio)、[SuperOdom](src/nav_localization/superodom) |
| 建图 | [CT-LIO](src/nav_mapping/ct_lio)、[LIGO](src/nav_mapping/ligo)、[FAST-LIO2](src/nav_mapping/fast_lio2) |

## 安装与构建

以下命令假设工作空间位于 `~/nav_ws`，已安装 ROS 2 Humble 及待构建软件包的依赖。下文的 Go2 仿真示例使用 Gazebo Fortress 和 ROS–Gazebo 桥接，默认步态控制还需 Python 能导入 `torch`。

```bash
cd ~/nav_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

建图和定位各自维护依赖。首次使用下面示例中的 Elevator-LIO 时，在单独终端构建：

```bash
cd ~/nav_ws/src/nav_localization/elevator_lio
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

**终端二｜启动 Elevator-LIO 无图定位。** 保持机器人静止，等待初始化完成。

```bash
cd ~/nav_ws/src/nav_localization/elevator_lio
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch lio go2_odom_nomap.launch.py use_sim_time:=true
```

**在 RViz 中发送目标。** 将 Fixed Frame 设为定位输出的全局参考系（默认 `map`）。收到有效定位后，选择 **3D Nav Goal**（快捷键 **G**），左键拖动设置目标位置和朝向。工具的 **Height** 填写目标处机身在该参考系中的高度。松开左键后，导航开始执行。

## 场景与运行方式

| 用途 | 入口与操作 |
| --- | --- |
| 密集障碍 | 在上面的仿真命令中切换 `100.world`、`300.world` 或 `500.world`。[场景文件](src/nav_simulation/sim_worlds/obstacles/worlds) |
| 多楼层 | 使用 `floor_world` 包中的 `worlds/floor.world`，添加 `terrain:=floor` 并设置出生位姿 `x:=-5.3 y:=6.5 z:=0.40 yaw:=-1.5708`。[楼层场景](src/nav_simulation/sim_worlds/floor/worlds) |
| 有图定位 | 终端二改用 `go2_odom.launch.py`，通过 `map:=/path/to/map.pcd` 选择与场景对应的地图，在 RViz 用 **2D Pose Estimate** 给出初始位置和朝向。先验 PCD 需自行准备。 |
| 遥控建图 | 仿真入口添加 `mode:=mapping`，在单独终端启动对应入口，CT-LIO 用 `run_go2.launch.py`，FAST-LIO2 和 LIGO 用 `mapping_go2.launch.py`。[建图工作空间](src/nav_mapping) |
| 实物导航 | 启动传感器驱动与定位，核对坐标系、外参和速度指令话题，然后运行 `ros2 launch nav_core nav_core.launch.py use_sim_time:=false`。 |

三张密集障碍世界沿用 SCAN 模拟器 Mockamap 的抽样顺序和种子 127，按论文的 40 × 20 m 区域、0.2–0.5 m 柱宽和本地仿真配置的 2 m 柱高生成。100 柱和 300 柱分别取 500 柱序列的前 100 根和 300 根。[场景测试](src/nav_simulation/sim_worlds/obstacles/test/test_pillars.py)逐柱核对物理碰撞盒和显示网格。Gazebo 使用实体柱与仿真雷达，和 MARSIM 的点云采样存在差异。论文没有给出图 7 对应的随机种子。

## 配置与运行控制

通过 `global_planner`、`local_planner`、`plan_optimizer` 和 `controller` 分别选择全局规划器、局部规划器、优化器和跟踪控制器。接入机器人时，在 `odom_robo` 配置定位 IMU 到本体的外参，在 `interfaces` 指定定位、传感器和速度话题。[框架配置](src/nav_core/config/nav_core.yaml)

同一场景下更换局部规划器时，只修改 `local_planner` 后重新启动。场景用 `terrain: flat`（默认平地）或 `terrain: floor`（跨层）指定，命令行 `terrain:=...` 优先。该设置不会更换世界文件或出生位姿。仿真步态辅助默认随地形切换，局部模块自行选择包内配置。手动传入的 `terrain_assist` 和 `planner_config` 分别覆盖对应的自动选择，切换模块前应移除专用参数。

关闭全局规划时，框架把目标点直接交给下一阶段。使用 `global_planner: fixed_route_planner` 时，用 `global_planner_config:=/绝对路径/route.yaml` 提供同一坐标系的路线，需自行核实路线与场景是否匹配。局部规划和独立优化分别设为 `false` 时，框架原样转发上一阶段路径。当前没有注册独立优化器，局部算法内部的优化仍由各模块执行。

`/pause` 和 `/emergency_stop` 均为 `std_msgs/msg/Bool`，默认值为 `false`。两者的触发与恢复过程见[任务状态机](#任务状态机)。

## 致谢与许可

感谢以下项目的作者和贡献者。

**定位**

- [Super-LIO](https://github.com/Liansheng-Wang/Super-LIO)
- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)
- [Elevator-LIO](https://github.com/xiaofan4122/Elevator-LIO)
- [SuperOdom](https://github.com/superxslam/SuperOdom)

**建图**

- [CT-LIO](https://github.com/chengwei0427/ct-lio)
- [LIGO](https://github.com/Joanna-HE/LIGO.)
- [FAST-LIO2](https://github.com/hku-mars/FAST_LIO)

**局部规划**

- [SCAN-Planner](https://github.com/wuyi2121/SCAN-Planner)
- [EGO-Planner-2D](https://github.com/JackJu-HIT/Ego-Planner-2D-ROS2/tree/develop)（二维实现）
- [EGO-Planner-3D](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/ros2_version)
- [ART-Planner](https://github.com/leggedrobotics/art_planner)
- [CMU-Planner](https://github.com/SJTU-MKH/cmu_planner)，源自 [Autonomous Exploration Development Environment](https://github.com/HongbiaoZ/autonomous_exploration_development_environment)

**仿真**

- [rl_sar](https://github.com/fan-ziqi/rl_sar) 提供 Go2 仿真使用的预训练步态策略，对应的训练项目为 [robot_lab](https://github.com/fan-ziqi/robot_lab)。
- [Legbot 3D Navigation](https://github.com/Robot-Nav/legbot_3D_Nav) 提供多楼层仿真场景。

各算法、模型及第三方依赖的许可见对应软件包。

框架新增代码 © 2026 Yiliang Zhou。[导航核心许可证](src/nav_core/LICENSE)
