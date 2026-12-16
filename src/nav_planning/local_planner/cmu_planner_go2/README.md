# CMU-Planner

在导航配置中选择 `local_planner: cmu_planner_go2`。地形分析节点处理点云，局部规划节点结合地形和导航目标选取候选路径。两个节点由同一个[启动文件](launch/local_planner.launch.py)加载。

- [地形分析参数](config/terrain_analysis.yaml)
- [局部路径选择参数](config/local_planner.yaml)

本包适配自 [cmu_planner](https://github.com/SJTU-MKH/cmu_planner)。原始自主探索系统及其使用说明见 [CMU 项目主页](https://www.cmu-exploration.com)。

### Go2 跨层配置

平地沿用默认参数。加载 `floor.world` 后，仿真入口自动启用步态辅助，并按全局规划开关选择下表所列 YAML。显式传入 `planner_config` 时优先采用指定文件。启动文件先加载默认参数，再应用覆盖项。

| 全局规划 | 配置文件 | 作用 |
| --- | --- | --- |
| `false`，依次发送各层目标 | [local_planner_floor.yaml](config/local_planner_floor.yaml) | 将初始基元方向相对目标方向的偏差限制在 45° 内，避免在平台转角倒向下层通道 |
| `fixed_route_planner`，提供整条路线 | [local_planner_floor_fixed.yaml](config/local_planner_floor_fixed.yaml) | 沿三维路线前视 1.25 m，保留 90° 候选方向范围 |

`reference_lookahead` 仅用于从全局路线取局部目标，默认等于 `adjacentRange`。前视距离包含机器人回到路线投影点的三维距离。若机器人离上次确认的投影点超过前视距离，先返回该点，暂停沿路线推进。感知范围仍为 4.25 m。

CMU 使用平面基元，任务完成按三维距离判断。到达目标的正上方或正下方时，若选出了基元但高度仍超差，节点报告楼层不符。该状态与原生评分没有可用基元分开报告。
