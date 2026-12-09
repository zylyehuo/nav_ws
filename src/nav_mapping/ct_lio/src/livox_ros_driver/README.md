# Livox ROS 2 驱动（Humble）

包名 `livox_ros_driver2`，基于 Livox v1.2.4，仅保留 ROS 2 实现，使用本工作空间的 Livox SDK2。适用 MID360 / HAP。

从工作空间根目录执行 `./build.sh`，无需在驱动目录单独构建。

## 配置和启动

在 `config/MID360_config.json` 或 `config/HAP_config.json` 设置设备 IP 与主机 IP，主机网卡应与设备网络配置匹配。编辑后重新运行根目录 `./build.sh` 同步配置。

```bash
source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
# HAP
ros2 launch livox_ros_driver2 msg_HAP_launch.py
```

launch 文件在 `launch_ROS2/` 中：`xfer_format=1` 发布 `livox_ros_driver2/msg/CustomMsg`，用于 CT-LIO；`xfer_format=0` 发布 PointCloud2。`publish_freq` 设置发布频率，`multi_topic` 控制多雷达分话题，`frame_id` 设置消息坐标系。默认 CustomMsg 点云话题为 `/livox/lidar`，IMU 为 `/livox/imu`，需与 CT-LIO 配置一致。

带 RViz2 的入口为 `rviz_MID360_launch.py`、`rviz_HAP_launch.py`。真实硬件连接需在设备上验证。

源码和第三方许可见 `LICENSE.txt`。
