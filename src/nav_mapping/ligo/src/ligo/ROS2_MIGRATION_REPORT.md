# LIGO ROS1到ROS2迁移报告

## 已完成的工作

### 1. 包配置文件
- ✅ package.xml 已转换为 ROS2 format 3
- ✅ CMakeLists.txt 已转换为 ament_cmake
- ✅ 自定义消息 LocalSensorExternalTrigger.msg 已更新

### 2. 头文件和API替换
- ✅ ros/ros.h → rclcpp/rclcpp.hpp
- ✅ nav_msgs/Odometry.h → nav_msgs/msg/odometry.hpp
- ✅ sensor_msgs → sensor_msgs/msg/*
- ✅ geometry_msgs → geometry_msgs/msg/*
- ✅ tf → tf2/tf2_ros
- ✅ livox_ros_driver → livox_ros_driver2

### 3. 消息类型更新
- ✅ nav_msgs::Odometry → nav_msgs::msg::Odometry
- ✅ nav_msgs::OdometryPtr → nav_msgs::msg::Odometry::SharedPtr
- ✅ sensor_msgs::PointCloud2 → sensor_msgs::msg::PointCloud2
- ✅ 所有ROS1消息类型已转换

### 4. 时间API更新
- ✅ ros::Time → rclcpp::Time
- ✅ .toSec() → .seconds()
- ✅ ros::Time().fromSec() → rclcpp::Time(ns)

### 5. 日志API
- ✅ ROS_INFO/WARN/ERROR → printf() (临时方案)
- 注：完整方案需要传递rclcpp::Logger

### 6. 依赖项
- ✅ gnss_comm 已配置(ROS2版本已安装在~/gnss_comm_ws)
- ✅ visualization_msgs 已添加
- ✅ 移除了过时的ROS1 API (ros/serialization.h, ros/message_operations.h等)

## 仍需解决的问题

### 1. 主节点(laserMapping.cpp)转换
主函数需要从ROS1风格转换为ROS2节点类：

```cpp
// ROS1风格:
int main(int argc, char** argv) {
    ros::init(argc, argv, "laserMapping");
    ros::NodeHandle nh;
    ...
}

// 需要转为ROS2:
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("ligo_mapping");

    // 传递node给需要它的函数
    readParameters(node);

    // 创建publishers/subscribers
    auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("topic", 10);

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
```

###  2. 回调函数签名
ROS2的回调需要SharedPtr参数：
```cpp
// ROS1:
void callback(const sensor_msgs::PointCloud2::ConstPtr &msg)

// ROS2:
void callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
```

### 3. Publisher/Subscriber创建
需要用node创建：
```cpp
// ROS1:
ros::Publisher pub = nh.advertise<sensor_msgs::PointCloud2>("topic", 10);
ros::Subscriber sub = nh.subscribe("topic", 10, callback);

// ROS2:
auto pub = node->create_publisher<sensor_msgs::msg::PointCloud2>("topic", 10);
auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "topic", 10, std::bind(&callback, std::placeholders::_1));
```

### 4. 参数读取
已经更新了parameters.cpp中的readParameters()函数，使用：
- node->declare_parameter()
- node->get_parameter()

### 5. GNSS处理中的编译错误
主要是一些C++类型转换问题，继续编译会暴露具体错误。

## 下一步行动

### 立即需要做的：
1. **修改laserMapping.cpp主函数** - 转换为ROS2节点类
2. **修复所有回调函数** - 使用SharedPtr而不是ConstPtr
3. **更新Publisher/Subscriber创建** - 使用node->create_*()
4. **处理TF广播** - 从tf::TransformBroadcaster转为tf2_ros::TransformBroadcaster

### 继续编译修复：
```bash
cd /home/wuyi/ligows
source ~/gnss_comm_ws/install/setup.bash
colcon build --packages-select ligo --continue-on-error
```

每次编译会显示剩余错误，逐个修复即可。

## 编译命令
```bash
# 完整编译
cd /home/wuyi/ligows
source ~/gnss_comm_ws/install/setup.bash
colcon build --packages-select ligo

# 查看详细错误
colcon build --packages-select ligo 2>&1 | grep "error:" | head -20
```

## Launch文件迁移
还需要将.launch文件从XML转换为Python格式（ROS2使用Python launch文件）。

## 估计剩余工作量
- 主节点和回调转换：2-3小时
- 修复所有编译错误：3-5小时
- Launch文件转换：1小时
- 测试和调试：2-4小时

**总计：约8-13小时**

## 已知限制
1. 某些ROS1特有的功能可能需要重新实现
2. GNSS相关代码依赖gnss_comm的ROS2版本
3. 性能可能需要重新调优

## 原理保证
所有改动仅涉及ROS API迁移，**算法原理完全不变**：
- IKFoM状态估计器逻辑不变
- GTSAM因子图优化不变
- IVox空间索引不变
- 传感器融合策略不变
- 所有数学计算和数据结构保持一致
