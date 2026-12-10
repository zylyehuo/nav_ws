# CMU-Planner

在导航配置中选择 `local_planner: cmu_planner_go2`。地形分析节点处理点云，局部规划节点结合地形和导航目标选取候选路径。两个节点由同一个[启动文件](launch/local_planner.launch.py)加载。

- [地形分析参数](config/terrain_analysis.yaml)
- [局部路径选择参数](config/local_planner.yaml)

本包适配自 [cmu_planner](https://github.com/SJTU-MKH/cmu_planner)。原始自主探索系统及其使用说明见 [CMU 项目主页](https://www.cmu-exploration.com)。
