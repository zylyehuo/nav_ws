 <h1 align="center"> 测试 SuperOdometry: Lightweight LiDAR-inertial Odometry and Mapping
  </h1>

[comment]: <> (  <h2 align="center">PAPER</h2>)
  <h3 align="center">
  <a href="https://github.com/superxslam/SuperOdom">Original Github</a>
<!--   | <a href="******">Paper</a> -->
  </h3>
  <div align="center"></div>


~~~
CMU 的SRO论文，目前开源的代码仅仅是LiDAR-only and LiDAR–inertial odometry，支持两个特点：
1. Provides alignment risk prediction for ICP algorithms
2. Robust detection of environmental degeneracy

当前测试版本基于ROS 2 Humble
~~~

## 安装配置

#### Install Sophus
```bash
git clone http://github.com/strasdat/Sophus.git
cd Sophus && git checkout 97e7161
mkdir build && cd build
cmake .. -DBUILD_TESTS=OFF
make -j8 && sudo make install
```

#### Install GTSAM
```bash
git clone https://github.com/borglab/gtsam.git
cd gtsam && git checkout 4abef92
mkdir build && cd build
cmake \
  -DGTSAM_USE_SYSTEM_EIGEN=ON \
  -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF \
  ..
make -j6 && sudo make install
```

#### Install Ceres
```bash
sudo apt update 
sudo apt install libgoogle-glob-dev
git clone https://github.com/ceres-solver/ceres-solver.git
cd ceres-solver
git checkout f68321e7de8929fbcdb95dd42877531e64f72f66
mkdir build
cd build
cmake ..
make -j8  # Use number of cores you have, e.g., -j8 for 8 cores
sudo make install
```

#### 代码编译

创建ROS2工作空间

```bash
mkdir -p ~/SuperOdom_ws/src/
cd ~/SuperOdom_ws/src
git clone git@github.com:R-C-Group/SuperOdom.git
```

结构应该如下图所示:

```
ros2_ws/src
├── SuperOdom
├── livox_ros_driver2
└── rviz_2d_overlay_plugins
```
另外两个包 `livox_ros_driver2` 和 `rviz_2d_overlay_plugins` 下载如下:

- [Livox-ROS-driver2](https://github.com/Livox-SDK/livox_ros_driver2)
- [ROS2-jsk-plugin](https://github.com/teamspatzenhirn/rviz_2d_overlay_plugins)

```bash
git clone git@github.com:Livox-SDK/livox_ros_driver2.git
git clone git@github.com:teamspatzenhirn/rviz_2d_overlay_plugins.git
```

编译：

```bash
# 先安装SDK
cd ~
git clone https://github.com/Livox-SDK/Livox-SDK2.git
cd ./Livox-SDK2/
mkdir build
cd build
cmake .. && make -j
sudo make install


cd ~/SuperOdom_ws/src/livox_ros_driver2
./build.sh humble 
cd ~/SuperOdom_ws
colcon build

#最后要记得source一下，最好直接写到bashrc中
# source ~/SuperOdom_ws/install/local_setup.bash
echo "source ~/SuperOdom_ws/install/local_setup.bash" >> ~/.bashrc
```


## 测试SuperOdometry

* 采用demo数据集Livox-mid360, VLP-16 and OS1-128 sensor [Download Link](https://drive.google.com/drive/folders/1oA0kRFIH0_8oyD32IW1vZitfxYunzdBr?usp=sharing) 
* 运行节点：

```bash
# 此demo采用livox数据包
ros2 launch super_odometry livox_mid360.launch.py
# ros2 launch super_odometry os1_128.launch.py
# ros2 launch super_odometry vlp_16.launch.py

# 播放ROS2
# ros2 bag play $(YOUR_ROS2_DATASET)$
ros2 bag play /home/kwanwaipang/dataset/cmu-scafie

# RVIZ可视化
cd ~/SuperOdom_ws/src/SuperOdom/super_odometry
rviz2 -d ros2.rviz
```

### debug过程
* 找不到libgtsam.so.4
```bash
sudo apt install plocate
locate libgtsam.so.4
sudo ldconfig #强制刷新链接库缓存
```

* double check topic 名字`ros2 bag info $(YOUR_ROS2_bag)$`



### 实验效果

<div align="center">
  <img src="./doc/微信截图_20260203202924.png" width="100%" />
<figcaption>  
</figcaption>
</div>
