# SCAN-Planner

在导航配置中选择 `local_planner: scan_planner_go2`。规划器根据点云更新局部占用地图，沿参考路线生成避障 B 样条。导航框架通过 [local_planner.launch.py](launch/local_planner.launch.py) 加载节点，规划参数在 [planner.yaml](config/planner.yaml) 中设置。

算法与论文见 [SCAN-Planner 上游项目](https://github.com/wuyi2121/SCAN-Planner)。
