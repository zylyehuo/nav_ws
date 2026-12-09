# CT-LIO（ROS 2 Humble）

连续时间激光惯性里程计，使用 ESKF、IMU 初始化、点云去畸变和点到平面配准。

在工作空间根目录执行 `./build.sh` 构建；完整的安装、配置、回放和保存说明见 [工作空间 README](../../README.md)。

```bash
source install/setup.bash
ros2 launch ct_lio run_eskf_rslidar.launch.py
```

配置在本包 `config/` 中。修改后在工作空间根目录增量构建并重启节点；也可通过 launch 的 `config_path` 参数指定配置绝对路径。
