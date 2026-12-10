# EGO-Planner-3D

在导航配置中选择 `local_planner: ego_planner_3d_go2`。默认 [planner.yaml](config/planner.yaml) 使用 8 m 高的地图。单层平地实验可以选用 [planner_flat.yaml](config/planner_flat.yaml)，水平膨胀为 0.30 m，垂直膨胀为一个 0.10 m 栅格，地图覆盖起始地面上方 0.60 m。两份配置都启用上游单机示例的多候选绕障搜索。平地配置沿用上游单机示例的 7.5 m 规划前视、0.50 m 控制点软避障距离和 0.5 碰撞代价权重。0.30 m 水平膨胀决定哪些栅格被标记为占用，软避障距离用于给样条候选计算代价。

在现有导航启动命令末尾添加以下参数即可选择平地配置。公共控制器由导航框架独立配置。

```bash
planner_config:="$(ros2 pkg prefix --share ego_planner_3d_go2)/config/planner_flat.yaml"
```

本包的 ROS 2 入口是 [local_planner.launch.py](launch/local_planner.launch.py)，由导航框架加载。无人机和集群仿真示例见 [EGO-Planner-Swarm 上游 ROS 2 分支](https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/ros2_version)。
