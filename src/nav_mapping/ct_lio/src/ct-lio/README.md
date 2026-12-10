# CT-LIO（ROS 2 Humble）

连续时间激光惯性里程计，使用 ESKF、IMU 初始化、点云去畸变和点到平面配准。

在工作空间根目录执行 `./build.sh` 构建；完整的安装、配置、回放和保存说明见 [工作空间 README](../../README.md)。

```bash
source install/setup.bash
ros2 launch ct_lio run_go2.launch.py
```

Go2 入口读取 [mapping_go2.yaml](config/mapping_go2.yaml)。MID-360 使用 `run_mid360.launch.py`，读取 [mapping_mid360.yaml](config/mapping_mid360.yaml)。
