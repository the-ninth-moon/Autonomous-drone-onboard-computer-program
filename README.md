# Drone Server Bridge (机载端桥接程序)

`drone_server_bridge`，用于连接无人机飞控（PX4）、机载传感器与远程控制服务器。它充当了无人机与云端/地面站之间的核心通信桥梁。

## 主要功能

* **多模式飞控接口**：
    * **PX4 模式**：通过 MAVSDK 连接真实飞控或 SITL 仿真器，支持 Offboard 速度/位置控制、自动起降、返航等。
    * **Mock 模式**：提供模拟飞行控制器，用于在无硬件环境下测试通信链路与服务器交互。
* **网络通信**：
    * 基于 UDP 协议与远程服务器建立双向连接。
    * 实时上报遥测数据（经纬度、高度、速度、四元数姿态、电池信息）。
    * 接收并解析 JSON 格式的控制指令。
* **低延迟视频推流**：
    * 订阅 ROS 图像话题，使用 GStreamer + OpenCV 进行 H.264 编码。
    * 通过 RTMP 协议将视频流推送到流媒体服务器。
    * 支持动态配置码率 (Bitrate) 和关键帧间隔 (GOP)。
* **ROS 指令兼容**：
    * 监听本地 `/drone/cmd` 话题，允许其他 ROS 节点发送指令控制无人机。

## 🛠️赖环境

在编译之前，请确保已安装以下依赖库：

* **ROS** (Noetic / Melodic)
* **MAVSDK** (C++ 库，用于 PX4 通信)
* **OpenCV** (用于图像处理)
* **nlohmann_json** (用于 JSON 解析)
* **GStreamer Plugins** 这个库是为了适配树莓派4B的，随时会更换，也可自行使用其他传输方式，反正编译不过就把这里相关的代码删了好了

## 🚀 编译与安装

假设你的 ROS 工作空间位于 `~/vins_ws`：

```bash
cd ~/vins_ws
# 安装依赖 (如果尚未安装)
sudo apt-get install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

# 编译
catkin_make

# 刷新环境变量
source devel/setup.bash
