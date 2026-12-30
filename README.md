# rtsp_publisher — NVIDIA Jetson ROS1 C++17 低延迟硬件 RTSP 图传包

一个轻量、纯 C++17、**相机无关**的 ROS1（Noetic）硬件视频推流包，专为 **NVIDIA Jetson 平台（JetPack / L4T）** 设计。  
只要上游任意 ROS1 节点能够稳定发布 `sensor_msgs/Image`（普通 USB/MIPI 相机、事件相机渲染画面、视觉检测叠加图等），本节点均可直接借助 Jetson 硬件模块将画面编码为低延迟 H.264 RTSP/RTP 视频流，面向 **H16 / H16 Pro 无人机遥控器（QGroundControl）**、VLC、ffplay 等标准 RTSP 客户端推流。

> 本仓库是整套机载事件相机图传系统的核心推流组件。完整机载项目总览、一键脚本、依赖清单与从零部署笔记见总仓库：  
> **[unhurried-0/jetson-event-camera-rtsp](https://github.com/unhurried-0/jetson-event-camera-rtsp)**

---

## 一、核心特性与硬件适配

- **专为 NVIDIA Jetson 硬件管线优化（JetPack 5 / L4T R35+）**：
  - 依赖 Jetson 硬件插件 `nvvidconv`（VIC 硬件色彩空间转换与可选缩放）与 `nvv4l2h264enc`（NVENC 硬件 H.264 编码），**零 OpenCV 依赖**，彻底避免 CPU 软编或手工拼 NV12 UV 平面导致的色彩撕裂。
  - ARM64 **NEON SIMD** 加速 `bgr8` / `rgb8` → 4 字节 `BGRx` 打包（720p 打包仅 ~`0.8 ms`）。
- **相机无关，通用输入**：
  - 原生支持 `bgr8`、`rgb8`、`mono8`、`bgra8`、`rgba8` 五种常见 `sensor_msgs/Image` 编码格式；
  - `width=0, height=0` 自动跟随上游图像原生分辨率直出，也支持指定目标分辨率由 VIC 零 CPU 硬件缩放。
- **极致低延迟与无线图传专项调优（Jetson Orin NX 720p@30fps 实测机载总延迟 `9.8 ~ 21.9 ms`）**：
  - ROS 订阅 `queue_size=1` + `tcpNoDelay` + 单槽位条件变量事件驱动唤醒；
  - GStreamer `leaky=downstream` 单帧队列 + RTSP `latency=0` + `preset-level=1`（UltraFast）+ 无 B 帧；
  - 自动拦截并关闭 `GstRTSPServer` 内部动态创建的 `multiudpsink` 冗余 `sync` 时钟等待（编码出网 `enc_rtp` 从 `20.8 ms` 直降至 **`5.8 ~ 6.6 ms`**）；
  - CBR + 紧 `vbv-size = max(200KB, bitrate/20)` + `mtu=1200`，消除大关键帧 UDP 微突发；
  - `play-request` 阶段同 IP 会话去重 + 5 秒僵尸会话自动清理，杜绝遥控器多软件重复拉流冲爆空口；
  - 内置 `appsrc` / `rtph264pay` 轻量 Pad 探针，**每 2 秒自动打印分段延迟与实时出网码率**。

---

## 二、运行环境与依赖

- **硬件**：NVIDIA Jetson 系列（已在 Jetson Orin NX 16GB / L4T R35.5.0 实测验证）
- **系统与 ROS**：Ubuntu 20.04 + ROS1 Noetic
- **系统库**：`gstreamer1.0`、`libgstrtspserver-1.0-dev`、`libgstreamer-plugins-base1.0-dev` 及 JetPack 自带的 NVIDIA GStreamer 插件（`nvvidconv`、`nvv4l2h264enc`）

```bash
sudo apt-get update
sudo apt-get install -y \
  libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev \
  libgstrtspserver-1.0-dev \
  pkg-config
```

---

## 三、编译与通用用法

```bash
# 1. 克隆到你的 ROS1 工作空间 src 目录
cd ~/catkin_ws/src
git clone https://github.com/unhurried-0/rtsp_publisher.git

# 2. 编译（推荐使用 catkin build）
cd ~/catkin_ws
catkin build rtsp_publisher
source devel/setup.bash

# 3. 推流任意 ROS1 图像话题（示例：订阅 /camera/image_raw，监听本机 192.168.144.108:8554/stream=0）
roslaunch rtsp_publisher evk_rtsp.launch \
  image_topic:=/camera/image_raw \
  bind_address:=192.168.144.108 \
  port:=8554 \
  fps:=30 \
  bitrate:=6000000
```

客户端拉流观看（例如 VLC、QGroundControl 或 ffplay）：
```bash
ffplay -fflags nobuffer -flags low_delay -rtsp_transport udp rtsp://192.168.144.108:8554/stream=0
```

---

## 四、核心 ROS 参数说明

| 参数名 | 默认值 | 说明 |
| --- | --- | --- |
| `~image_topic` | `/renderer/image_raw` | 订阅的 `sensor_msgs/Image` 话题名 |
| `~bind_address` | `192.168.144.108` | RTSP 服务端绑定的本机网卡 IP（或 `0.0.0.0`） |
| `~port` | `8554` | RTSP 服务端口 |
| `~mount_path` | `/stream=0` | RTSP 挂载路径 |
| `~width` / `~height` | `0` / `0` | 输出分辨率；`0` 为保持输入原生分辨率，非 `0` 时由 `nvvidconv` 硬件缩放 |
| `~fps` | `30`（EVK）/ `60`（DAVIS） | 最大推流帧率（Hz） |
| `~bitrate` | `6000000` | CBR 目标码率（bit/s），无线图传推荐 `4000000 ~ 8000000` |
| `~max_qp` | `0`（EVK）/ `28`（DAVIS） | 量化上限；`0` 表示完全交由 CBR 控死码率防突发 |
| `~profile` | `4` | H.264 档次：`4` = High（CABAC、无 B 帧，推荐），`0` = Baseline |

运行后终端每 2 秒自动输出分段延迟：
```text
[Latency] fps=30.0/30.0 | render+ros=3.2ms + pack=0.8ms + enc_rtp=5.8ms => jetson=9.8ms | tx=1.00Mbps (drop=0 skip=0)
```

---

## 五、已实测验证的事件相机应用示例

虽然本节点本身相机无关，仓库内附带了针对两款事件相机的实测 `.launch` 预设：

1. **Prophesee EVK5 / EVK4（IMX646，原生 `1280×720@30fps`）**：
   - 配套优化后的 ROS1 驱动与极速渲染包见：**[unhurried-0/prophesee-evk5-optimized-package](https://github.com/unhurried-0/prophesee-evk5-optimized-package)**
   - 独立推流：`roslaunch rtsp_publisher evk_rtsp.launch`
   - Nodelet 零拷贝一体化：`roslaunch rtsp_publisher evk_nodelet_rtsp.launch`
2. **iniVation DAVIS346（原生 `346×260@60fps` 彩色 + 事件叠加）**：
   - 配套相机 ROS1 驱动包：**[uzh-rpg/rpg_dvs_ros](https://github.com/uzh-rpg/rpg_dvs_ros)**
   - 独立推流：`roslaunch rtsp_publisher davis346_rtsp.launch`

---

## 六、配套源码学习与排错文档

本包代码结构简洁、注释完整，附带 5 篇由浅入深的 C++17 / GStreamer / 多线程教程：

| 文档 | 内容 |
| --- | --- |
| [01_C++工程基础与像素内存布局.md](./docs/01_C++工程基础与像素内存布局.md) | CMake、`pkg-config`、头文件拆分、`BGRx` 对齐与 UV 撕裂根因 |
| [02_GStreamer管线与Jetson硬编解码详解.md](./docs/02_GStreamer管线与Jetson硬编解码详解.md) | GStreamer 管线模型、Jetson 硬编参数、`multiudpsink sync=false` 优化 |
| [03_C++核心精髓_RAII与C回调桥接.md](./docs/03_C++核心精髓_RAII与C回调桥接.md) | `unique_ptr` 自定义删除器、`static` 跳板与 `user_data` 互操作 |
| [04_多线程同步与优雅退出机制.md](./docs/04_多线程同步与优雅退出机制.md) | 3 线程模型、锁粒度、事件驱动条件变量唤醒与优雅退出 |
| [06_实战排错实录_从延迟卡顿到高清流畅.md](./docs/06_实战排错实录_从延迟卡顿到高清流畅.md) | 从双倍发包、328 KB 关键帧突发到 15W 功耗降频的真实排错复盘 |
