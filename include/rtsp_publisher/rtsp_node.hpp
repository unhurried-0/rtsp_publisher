#pragma once

#include "rtsp_publisher/gst_raii.hpp"

#include <ros/ros.h>
#include <sensor_msgs/Image.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

namespace rtsp_publisher {

// 节点配置参数（均可通过 ROS 私有参数 ~xxx 覆盖）
struct RtspConfig {
  std::string image_topic = "/renderer/image_raw";
  std::string bind_address = "192.168.144.108";
  int port = 8554;
  std::string mount_path = "/stream=0";
  int width = 0;           // 0 表示保持相机原生分辨率（不降采样）
  int height = 0;          // 0 表示保持相机原生分辨率（不降采样）
  int fps = 60;            // 最大推流帧率
  int bitrate = 6000000;   // CBR 目标码率（bit/s）
  int max_qp = 0;          // 0=由码控按 bitrate 自动调节；>0 则限制最大 QP
  int profile = 4;         // H.264 Profile: 4=High(CABAC, 无B帧), 0=Baseline
};

class RosToRtsp {
 public:
  explicit RosToRtsp(ros::NodeHandle& nh, const RtspConfig& config);
  ~RosToRtsp();

  // 禁止拷贝（内部持有线程和 GStreamer 资源）
  RosToRtsp(const RosToRtsp&) = delete;
  RosToRtsp& operator=(const RosToRtsp&) = delete;

  // 进入 GLib 主循环，阻塞直到 shutdown() 被调用
  void run();

  // 优雅关闭：停订阅 -> 停推帧线程 -> 停管道 -> 退出主循环
  void shutdown();

 private:
  // 最新一帧的“单槽位”数据，只在 ROS 回调与推帧线程之间交换
  struct FrameSlot {
    sensor_msgs::ImageConstPtr msg;
    std::chrono::steady_clock::time_point received_at;
    uint64_t seq = 0;
  };

  // 用于测量 GStreamer 管线内编码 + RTP 切包耗时的轻量环形记录（按 Buffer PTS 匹配）
  struct PtsStamp {
    GstClockTime pts = GST_CLOCK_TIME_NONE;
    std::chrono::steady_clock::time_point enter_time;
    bool counted = false;
  };

  void setupRtspServer();
  GstCapsPtr makeBgrxCaps(uint32_t width, uint32_t height) const;
  void closeClientSessions(GstRTSPClient* client);

  // ROS 回调（运行在 ros::AsyncSpinner 线程）
  void imageCallback(const sensor_msgs::ImageConstPtr& msg);
  void statsCallback(const ros::TimerEvent& event);

  // 独立推帧线程：新帧一到立刻被条件变量唤醒并推入 appsrc（受最大帧率 fps 限频）
  void pushLoop();

  // GStreamer / GLib 的 C 回调跳板函数（通过 user_data 恢复 this 指针）
  static void onMediaConfigure(GstRTSPMediaFactory* factory, GstRTSPMedia* media, gpointer user_data);
  static void onMediaPrepared(GstRTSPMedia* media, gpointer user_data);
  static void onDeepElementAdded(GstBin* bin, GstBin* sub_bin, GstElement* element, gpointer user_data);
  static void onMediaUnprepared(GstRTSPMedia* media, gpointer user_data);
  static void onNeedData(GstElement* src, guint length, gpointer user_data);
  static void onEnoughData(GstElement* src, gpointer user_data);
  static void onClientConnected(GstRTSPServer* server, GstRTSPClient* client, gpointer user_data);
  static void onPlayRequest(GstRTSPClient* client, GstRTSPContext* ctx, gpointer user_data);
  static void onClientClosed(GstRTSPClient* client, gpointer user_data);
  static gboolean onSessionPoolCleanup(gpointer user_data);
  static GstPadProbeReturn onAppsrcPadProbe(GstPad* pad, GstPadProbeInfo* info, gpointer user_data);
  static GstPadProbeReturn onPayPadProbe(GstPad* pad, GstPadProbeInfo* info, gpointer user_data);

  ros::NodeHandle nh_;
  RtspConfig cfg_;
  ros::Subscriber sub_;
  ros::Timer stats_timer_;

  // GStreamer / GLib 对象（由 RAII 智能指针托管）
  GMainLoopPtr loop_;
  GstRtspServerPtr server_;
  guint server_source_id_ = 0;
  guint cleanup_source_id_ = 0;

  // 仅在 GLib 主线程访问：按客户端 IP 记录当前活跃会话，防止同一台遥控器重复连接导致双倍发包
  std::unordered_map<std::string, GstRtspClientPtr> clients_by_ip_;

  // 多线程共享状态（全部由 mutex_ 保护）
  std::mutex mutex_;
  std::condition_variable cv_;
  FrameSlot latest_;
  uint64_t next_seq_ = 0;
  uint64_t last_pushed_seq_ = 0;

  GstElementPtr appsrc_;
  GstRtspMediaPtr media_;
  bool need_data_ = false;
  uint32_t caps_width_ = 0;
  uint32_t caps_height_ = 0;

  // 周期窗口统计（每 2 秒重置打印一次，实时反映各阶段延迟与带宽）
  std::chrono::steady_clock::time_point win_start_;
  uint64_t win_received_ = 0;
  uint64_t win_pushed_ = 0;
  uint64_t win_overwritten_ = 0;
  uint64_t win_backpressure_ = 0;
  double win_ros_ms_sum_ = 0.0;
  uint64_t win_ros_ms_cnt_ = 0;
  double win_pack_ms_sum_ = 0.0;

  // GStreamer 管线内编码+RTP耗时与出网码率统计（独立小锁，不阻塞主锁）
  std::mutex probe_mutex_;
  std::array<PtsStamp, 32> pts_ring_{};
  std::size_t pts_ring_idx_ = 0;
  double win_enc_ms_sum_ = 0.0;
  uint64_t win_enc_ms_cnt_ = 0;
  uint64_t win_rtp_bytes_ = 0;

  std::atomic<bool> stopping_{false};
  std::thread worker_;
};

}  // namespace rtsp_publisher
