# Go2 二维 EGO-Planner

本包独立编译和运行 JackJu 的二维规划器。机器人在水平 XY 栅格上搜索。二维回弹优化器为每个自由控制点优化 x、y 两个变量，生成供 Go2 跟踪的定时 B 样条采样路径。优化器、地图、搜索和 ROS 节点均在本包内。

## 接口与配置

节点接受定位里程计、世界坐标系点云，以及任务目标或全局参考路线。仅给定目标点时，局部直线遇障后可用本包的二维 A* 提供初始参考，再由 B 样条优化器生成轨迹。障碍高度筛选与硬膨胀在 [planner.yaml](config/planner.yaml) 设置，定时轨迹与几何路径的跟踪增益在 [controller.yaml](config/controller.yaml) 设置。

框架通过本包的 [launch 文件](launch/local_planner.launch.py) 启动本包的 local_planner。该规划器适用于地面 XY 导航，同一 XY 上的多层可通行空间无法通过一张平面占用图表达。

## 来源

[JackJu 二维车辆实现](https://github.com/JackJu-HIT/Ego-Planner-2D-ROS2) · [Zhou 等人的 EGO-Planner 论文](https://arxiv.org/abs/2008.08835)
