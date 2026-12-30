#pragma once

#include <sensor_msgs/Image.h>

#include <cstdint>

namespace rtsp_publisher {

// 将常见 ROS 图像（bgr8 / rgb8 / mono8 / bgra8 / rgba8）打包为紧凑的 BGRx（每像素 4 字节）。
// 为什么选 BGRx？
// 1. Jetson 的 nvvidconv 硬件模块原生支持 BGRx -> NV12(NVMM) 硬件转换和缩放，无需 OpenCV 和手写 YUV。
// 2. 每像素 4 字节天然满足 GStreamer 默认的 4 字节行对齐，避免 346 这种非 4 倍数宽度出现画面斜切。
// dst 必须至少有 msg.width * msg.height * 4 字节空间。
bool packImageToBgrx(const sensor_msgs::Image& msg, uint8_t* dst);

}  // namespace rtsp_publisher
