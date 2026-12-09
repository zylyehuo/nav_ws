# Go2 二维 EGO-Planner

本包独立编译和运行 JackJu 的二维规划器。机器人在水平 XY 栅格上搜索。二维回弹优化器为每个自由控制点优化 x、y 两个变量，生成供 Go2 跟踪的定时 B 样条采样路径。优化器、地图、搜索和 ROS 节点均在本包内。

## 接口与配置

节点接受定位里程计、世界坐标系点云和全局阶段下发的单点目标或参考路线。单点模式把任务首次规划的位置和目标保存为两点路线，重规划沿用这条路线；多点模式使用全局给定的路线。节点按二维上游的方式对路线做两遍采样，取最近点前方最多 50 个参考点，交给本包的回弹优化器。单点模式可通过正的 `planning_horizon` 进一步限制参考弧长。当 A* 路径与控制点投影没有交点且搜索将越界时，节点放弃本次解，并重新检查上一条曲线的可执行前缀。控制器接收经栅格检查的样条段。公共 PID 按样条时间跟踪位置，沿曲线向前看 1 m 确定机身朝向。障碍高度筛选与硬膨胀在 [planner.yaml](config/planner.yaml) 设置，公共控制器的规划器专用参数在 [controller.yaml](config/controller.yaml) 设置。

框架通过本包的 [launch 文件](launch/local_planner.launch.py) 启动本包的 local_planner。该规划器适用于地面 XY 导航，同一 XY 上的多层可通行空间无法通过一张平面占用图表达。

## 来源

[JackJu 二维车辆实现](https://github.com/JackJu-HIT/Ego-Planner-2D-ROS2) · [Zhou 等人的 EGO-Planner 论文](https://arxiv.org/abs/2008.08835)
