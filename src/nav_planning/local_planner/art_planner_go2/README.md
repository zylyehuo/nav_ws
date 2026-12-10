# ART-Planner

在导航配置中选择 `local_planner: art_planner_go2`。Go2 默认配置使用高程地图和几何可达性进行规划，模式为 `lazy_prm_star_min_update`。[规划参数](config/planner.yaml) · [ROS 2 启动入口](launch/local_planner.launch.py)

## 上游项目与论文

Sampling based path planning for ANYmal, based on 2.5D height maps using learned motion cost.

**Author:** Lorenz Wellhausen

**Maintainer:** Lorenz Wellhausen, [lorenwel@ethz.ch](mailto:lorenwel@ethz.ch)

©2021 ETH Zurich

If you use this work in an academic context, please cite:

Use with motion cost (`prm_motion_cost`) [Paper link](https://arxiv.org/abs/2303.01420):

```
@inproceedings{wellhausen2023artplanner,
  title={ArtPlanner: Robust Legged Robot Navigation in the Field},
  author={Wellhausen, Lorenz and Hutter, Marco},
  booktitle={Field Robotics},
  year={2023}
}
```

Use without motion cost (`lazy_prm_star_min_update`) [Paper link](https://www.research-collection.ethz.ch/bitstream/handle/20.500.11850/507668/1/2021_iros_wellhausen_planner_final_version.pdf):

```
@inproceedings{wellhausen2021rough,
  title={Rough Terrain Navigation for Legged Robots using Reachability Planning and Template Learning},
  author={Wellhausen, Lorenz and Hutter, Marco},
  booktitle={2021 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS 2021)},
  year={2021}
}
```

上游 ANYmal 的构建步骤、ROS 接口和学习代价模型说明见 [ANYmal Rough Terrain Planner](https://github.com/leggedrobotics/art_planner)。
