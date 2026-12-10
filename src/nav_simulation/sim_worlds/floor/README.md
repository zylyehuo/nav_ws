# floor_world

多楼层 Gazebo 场景，移植自 [Legbot 3D Navigation](https://github.com/Robot-Nav/legbot_3D_Nav)，随本工作空间用于 Gazebo Fortress。场景文件为 [floor.world](worlds/floor.world)，建筑模型为 [floor.dae](meshes/floor.dae)。

加载导航工作空间后，可用下列命令启动 Go2。定位与目标设置见[导航框架快速开始](../../../../README.md)。

```bash
ros2 launch nav_core nav_core_sim_go2.launch.py \
  world:="$(ros2 pkg prefix --share floor_world)/worlds/floor.world" \
  x:=-5.3 y:=6.5 z:=0.40 yaw:=-1.5708
```

本包采用 [Apache License 2.0](LICENSE)。上游完整系统的依赖及第三方声明见原项目。
