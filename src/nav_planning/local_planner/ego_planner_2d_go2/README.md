# Go2 二维 EGO-Planner

本包独立编译和运行 JackJu 的二维规划器。机器人在水平 XY 栅格上搜索。二维回弹优化器为每个自由控制点优化 x、y 两个变量，生成供 Go2 跟踪的定时 B 样条采样路径。优化器、地图、搜索和 ROS 节点均在本包内。

## 接口与配置

节点接受定位里程计、世界坐标系点云和全局阶段下发的单点目标或参考路线。单点模式在局部观测范围内建立参考线。直线受阻时用二维 A* 绕开障碍，保留栅格中可以直连的线段。后续规划从机器人当前位置接续该参考线，按规划视距截取并拟合 B 样条。多点路线模式沿输入路线取参考点。障碍高度筛选与硬膨胀在 [planner.yaml](config/planner.yaml) 设置，公共控制器的规划器专用参数在 [controller.yaml](config/controller.yaml) 设置。

框架通过本包的 [launch 文件](launch/local_planner.launch.py) 启动本包的 local_planner。该规划器适用于地面 XY 导航，同一 XY 上的多层可通行空间无法通过一张平面占用图表达。

## 来源

[JackJu 二维车辆实现](https://github.com/JackJu-HIT/Ego-Planner-2D-ROS2) · [Zhou 等人的 EGO-Planner 论文](https://arxiv.org/abs/2008.08835)
