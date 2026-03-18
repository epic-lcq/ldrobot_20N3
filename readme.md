## 乐动 SSL_20N3 线激光雷达 ROS2 驱动，支持SSL_20N、SSL_20N3两种线激光雷达

### 1. 项目简介

本包为乐动 SSL_20N3 固态线激光雷达的 ROS2 驱动，主要功能：

- 通过串口读取雷达原始数据  
- 调用官方 SDK（`sdk_ldrobotsensorteam_ssl20n3_*.so`）进行数据解析  
- 发布 `sensor_msgs/msg/LaserScan` 数据到 ROS2 网络  

支持多雷达实例，在同一台设备上启动多路 SSL_20N3。

---

### 2. 依赖环境

- **操作系统**：Ubuntu 24.04（其他版本自行评估）  
- **ROS 版本**：ROS 2 Jazzy  
- **编译工具**：`colcon`, `cmake >= 3.8`, `gcc/g++`  
- **硬件依赖**：USB 转串口设备，用户需具备串口读写权限（建议加入 `dialout` 组）  

```bash
sudo usermod -a -G dialout $USER
newgrp dialout
```

---

### 3. 工程结构

仓库根目录（ROS2 工作空间）大致结构如下：

- `src/ldrobot_20N3/`  
  - `include/line_drive/`：驱动相关 C++ 头文件（`line_drive_node.hpp`, `lidar_serial.hpp` 等）  
  - `src/`：ROS2 节点与底层串口/协议实现（`line_drive_node.cpp`, `lidar_serial.cpp`, `rtrnet.cpp` 等）  
  - `config/`：参数配置文件（串口名、雷达数量、发布 Topic 名等）  
  - `launch/`：多雷达启动文件，例如 `muti_ssl20n3.launch.py`  
  - `sdk_ldrobotsensorteam_ssl20n3_.../`：官方提供的 SSL_20N3 SDK（`include/` 和 `lib/` 目录内含 `rtrnet.h`、`cmd_interface_linux.h` 及 `libldlidar_driver_ssl_shared.so`）  
  - `CMakeLists.txt`：ROS2 包构建脚本，负责链接 SDK `.so` 与包含头文件  

---

### 4. 编译与安装

在 ROS2 工作空间根目录下（包含 `src/ldrobot_20N3`）执行：

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch ssl20N3_drive ssl20N3_drive.launch.py
```


### 5. 运行示例

1. 根据实际硬件情况，编辑 `config/param.yaml` 中的串口名称、雷达数量等参数。  
2. 使用多雷达启动文件（示例）：

```bash
ros2 launch ssl20N3_drive ssl20N3_drive.launch.py
ros2 launch ssl20N3_drive muti_ssl20n3.launch.py
```

如需在 GitHub 上 PR / 开分支，请在 `readme.md` 中补充你使用的具体硬件型号、串口参数以及修改内容，方便后续维护与协作。