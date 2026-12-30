#include "rtsp_publisher/rtsp_node.hpp"

#include <glib-unix.h>
#include <gst/gst.h>
#include <ros/ros.h>

#include <csignal>
#include <exception>

namespace {

// 由 GLib 事件循环安全触发的 Ctrl+C / SIGTERM 回调，避免在异步信号上下文里直接操作锁
gboolean onUnixSignal(gpointer user_data) {
  auto* node = static_cast<rtsp_publisher::RosToRtsp*>(user_data);
  ROS_INFO("Signal received, shutting down RTSP node...");
  node->shutdown();
  return G_SOURCE_REMOVE;
}

}  // namespace

int main(int argc, char** argv) {
  gst_init(&argc, &argv);
  // 禁用 ROS 默认的 SIGINT 处理器，统一交给 GLib 的 g_unix_signal_add 优雅退出
  ros::init(argc, argv, "ros_to_rtsp_cpp",
            ros::init_options::AnonymousName | ros::init_options::NoSigintHandler);

  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  rtsp_publisher::RtspConfig cfg;
  pnh.param<std::string>("image_topic", cfg.image_topic, cfg.image_topic);
  pnh.param<std::string>("bind_address", cfg.bind_address, cfg.bind_address);
  pnh.param<int>("port", cfg.port, cfg.port);
  pnh.param<std::string>("mount_path", cfg.mount_path, cfg.mount_path);
  pnh.param<int>("width", cfg.width, cfg.width);
  pnh.param<int>("height", cfg.height, cfg.height);
  pnh.param<int>("fps", cfg.fps, cfg.fps);
  pnh.param<int>("bitrate", cfg.bitrate, cfg.bitrate);
  pnh.param<int>("max_qp", cfg.max_qp, cfg.max_qp);
  pnh.param<int>("profile", cfg.profile, cfg.profile);

  try {
    rtsp_publisher::RosToRtsp node(nh, cfg);

    g_unix_signal_add(SIGINT, onUnixSignal, &node);
    g_unix_signal_add(SIGTERM, onUnixSignal, &node);

    // ROS 回调运行在独立的 AsyncSpinner 线程；主线程专注运行 GLib RTSP 事件循环
    ros::AsyncSpinner spinner(1);
    spinner.start();

    node.run();

    spinner.stop();
    ros::shutdown();
  } catch (const std::exception& e) {
    ROS_FATAL("RTSP node failed: %s", e.what());
    return 1;
  }
  return 0;
}
