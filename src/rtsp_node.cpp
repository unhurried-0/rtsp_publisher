#include "rtsp_publisher/rtsp_node.hpp"
#include "rtsp_publisher/pixel_pack.hpp"

#include <gst/app/gstappsrc.h>

#include <algorithm>
#include <sstream>
#include <stdexcept>

namespace rtsp_publisher {

RosToRtsp::RosToRtsp(ros::NodeHandle& nh, const RtspConfig& config)
    : nh_(nh),
      cfg_(config),
      loop_(g_main_loop_new(nullptr, FALSE)),
      win_start_(std::chrono::steady_clock::now()) {
  setupRtspServer();

  // queue_size = 1 + tcpNoDelay：保证只收最新帧，避免旧帧在 ROS 队列里越积越多。
  sub_ = nh_.subscribe(
      cfg_.image_topic, 1, &RosToRtsp::imageCallback, this,
      ros::TransportHints().tcpNoDelay());

  worker_ = std::thread(&RosToRtsp::pushLoop, this);
  stats_timer_ = nh_.createTimer(ros::Duration(2.0), &RosToRtsp::statsCallback, this);

  const std::string out_size = (cfg_.width > 0 && cfg_.height > 0)
                                   ? (std::to_string(cfg_.width) + "x" + std::to_string(cfg_.height))
                                   : "native";
  const int vbv_size = std::max(200000, cfg_.bitrate / 20);
  ROS_INFO("RTSP C++ node started: rtsp://%s:%d%s | topic=%s | out=%s@%dfps CBR=%d vbv=%d max_qp=%d profile=%d",
           cfg_.bind_address.c_str(), cfg_.port, cfg_.mount_path.c_str(),
           cfg_.image_topic.c_str(), out_size.c_str(), cfg_.fps, cfg_.bitrate, vbv_size, cfg_.max_qp, cfg_.profile);
}

RosToRtsp::~RosToRtsp() {
  shutdown();
}

void RosToRtsp::setupRtspServer() {
  server_.reset(gst_rtsp_server_new());
  gst_rtsp_server_set_address(server_.get(), cfg_.bind_address.c_str());
  gst_rtsp_server_set_service(server_.get(), std::to_string(cfg_.port).c_str());

  // 硬件流水线：原始 BGRx -> 丢弃旧帧的单帧队列 -> nvvidconv 硬件转 NV12(NVMM) -> H.264 硬编 -> RTP 打包
  // 使用紧 VBV 的 CBR 防止关键帧微突发撑爆 H16 无线 UDP 缓冲区。
  std::ostringstream pipeline;
  pipeline
      << "( appsrc name=src is-live=true block=false format=time do-timestamp=true "
      << "! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream "
      << "! nvvidconv "
      << "! video/x-raw(memory:NVMM),format=NV12";
  if (cfg_.width > 0 && cfg_.height > 0) {
    pipeline << ",width=" << cfg_.width << ",height=" << cfg_.height;
  }
  pipeline
      << ",framerate=" << cfg_.fps << "/1"
      << ",pixel-aspect-ratio=1/1 "
      << "! nvv4l2h264enc bitrate=" << cfg_.bitrate
      << " control-rate=1 vbv-size=" << std::max(200000, cfg_.bitrate / 20)
      << " preset-level=1 maxperf-enable=true profile=" << cfg_.profile
      << " num-B-Frames=0";
  if (cfg_.max_qp > 0) {
    const int i_qp = cfg_.max_qp > 14 ? (cfg_.max_qp - 2) : cfg_.max_qp;
    pipeline << " qp-range=12," << cfg_.max_qp << ":12," << i_qp << ":12," << cfg_.max_qp;
  }
  pipeline
      << " iframeinterval=" << cfg_.fps << " idrinterval=" << cfg_.fps
      << " insert-sps-pps=true insert-vui=true "
      << "! h264parse "
      << "! rtph264pay name=pay0 pt=96 config-interval=1 mtu=1200 )";

  // 注意：gst_rtsp_mount_points_add_factory 会接管 factory 的所有权，所以这里不用 unique_ptr 释放它。
  GstRTSPMediaFactory* factory = gst_rtsp_media_factory_new();
  gst_rtsp_media_factory_set_launch(factory, pipeline.str().c_str());
  gst_rtsp_media_factory_set_shared(factory, TRUE);
  gst_rtsp_media_factory_set_latency(factory, 0);  // 关键：去掉默认 200ms 延迟缓冲
  g_signal_connect(factory, "media-configure", G_CALLBACK(&RosToRtsp::onMediaConfigure), this);

  GstRtspMountPointsPtr mounts(gst_rtsp_server_get_mount_points(server_.get()));
  gst_rtsp_mount_points_add_factory(mounts.get(), cfg_.mount_path.c_str(), factory);

  g_signal_connect(server_.get(), "client-connected", G_CALLBACK(&RosToRtsp::onClientConnected), this);

  server_source_id_ = gst_rtsp_server_attach(server_.get(), nullptr);
  if (server_source_id_ == 0) {
    throw std::runtime_error("Failed to bind RTSP server at " + cfg_.bind_address + ":" +
                             std::to_string(cfg_.port));
  }

  // 每 5 秒清理一次过期 RTSP 会话，防止客户端异常断网后僵尸 UDP 会话滞留
  cleanup_source_id_ = g_timeout_add_seconds(5, &RosToRtsp::onSessionPoolCleanup, this);
}

GstCapsPtr RosToRtsp::makeBgrxCaps(uint32_t width, uint32_t height) const {
  std::ostringstream caps_str;
  caps_str << "video/x-raw,format=BGRx"
           << ",width=" << width
           << ",height=" << height
           << ",framerate=" << cfg_.fps << "/1"
           << ",pixel-aspect-ratio=1/1";
  return GstCapsPtr(gst_caps_from_string(caps_str.str().c_str()));
}

void RosToRtsp::closeClientSessions(GstRTSPClient* client) {
  if (!client || !server_) {
    return;
  }
  // 1. 立即移除该旧客户端在 SessionPool 中的所有会话，立刻停止其 UDP RTP 推流（不等 60s 默认超时）
  GstRtspSessionPoolPtr pool(gst_rtsp_server_get_session_pool(server_.get()));
  if (pool) {
    auto remove_session = [](GstRTSPClient*, GstRTSPSession* sess, gpointer pool_ptr) -> GstRTSPFilterResult {
      auto* p = static_cast<GstRTSPSessionPool*>(pool_ptr);
      gst_rtsp_session_pool_remove(p, sess);
      return GST_RTSP_FILTER_REMOVE;
    };
    GList* removed = gst_rtsp_client_session_filter(client, remove_session, pool.get());
    g_list_free(removed);
  }
  // 2. 关闭旧客户端的 TCP 控制连接
  gst_rtsp_client_close(client);
}

void RosToRtsp::run() {
  g_main_loop_run(loop_.get());
}

void RosToRtsp::shutdown() {
  // exchange 保证 shutdown() 即使被调用多次也只执行一次清理
  if (stopping_.exchange(true)) {
    return;
  }

  sub_.shutdown();
  stats_timer_.stop();

  // 唤醒可能正在等待新帧或限频睡眠的推帧线程，并等待它安全退出
  cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }

  GstRtspMediaPtr media_to_stop;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    media_to_stop = std::move(media_);
    appsrc_.reset();
    need_data_ = false;
  }
  if (media_to_stop) {
    GstElementPtr elem(gst_rtsp_media_get_element(media_to_stop.get()));
    if (elem) {
      gst_element_set_state(elem.get(), GST_STATE_NULL);
    }
  }

  clients_by_ip_.clear();
  if (cleanup_source_id_ != 0) {
    g_source_remove(cleanup_source_id_);
    cleanup_source_id_ = 0;
  }
  if (server_source_id_ != 0) {
    g_source_remove(server_source_id_);
    server_source_id_ = 0;
  }
  if (loop_ && g_main_loop_is_running(loop_.get())) {
    g_main_loop_quit(loop_.get());
  }
}

void RosToRtsp::imageCallback(const sensor_msgs::ImageConstPtr& msg) {
  const auto now_steady = std::chrono::steady_clock::now();
  double ros_ms = -1.0;
  if (!msg->header.stamp.isZero()) {
    const double diff_ms = (ros::Time::now() - msg->header.stamp).toSec() * 1000.0;
    if (diff_ms >= 0.0 && diff_ms < 10000.0) {
      ros_ms = diff_ms;
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (latest_.msg && latest_.seq != last_pushed_seq_) {
      ++win_overwritten_;
    }
    ++next_seq_;
    // 只拷贝智能指针（O(1)），完全不拷贝几 MB 的图像像素数据
    latest_.msg = msg;
    latest_.received_at = now_steady;
    latest_.seq = next_seq_;
    ++win_received_;
    if (ros_ms >= 0.0) {
      win_ros_ms_sum_ += ros_ms;
      ++win_ros_ms_cnt_;
    }
  }
  cv_.notify_one();
}

void RosToRtsp::statsCallback(const ros::TimerEvent&) {
  const auto now = std::chrono::steady_clock::now();
  double elapsed_sec = 2.0;
  uint64_t received = 0;
  uint64_t pushed = 0;
  uint64_t overwritten = 0;
  uint64_t skipped = 0;
  double avg_ros_ms = 0.0;
  double avg_pack_ms = 0.0;
  bool has_client = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    elapsed_sec = std::max(0.001, std::chrono::duration<double>(now - win_start_).count());
    win_start_ = now;
    received = win_received_;
    pushed = win_pushed_;
    overwritten = win_overwritten_;
    skipped = win_backpressure_;
    avg_ros_ms = win_ros_ms_cnt_ > 0 ? (win_ros_ms_sum_ / static_cast<double>(win_ros_ms_cnt_)) : 0.0;
    avg_pack_ms = pushed > 0 ? (win_pack_ms_sum_ / static_cast<double>(pushed)) : 0.0;
    has_client = (appsrc_ != nullptr);

    win_received_ = 0;
    win_pushed_ = 0;
    win_overwritten_ = 0;
    win_backpressure_ = 0;
    win_ros_ms_sum_ = 0.0;
    win_ros_ms_cnt_ = 0;
    win_pack_ms_sum_ = 0.0;
  }

  double avg_enc_ms = 0.0;
  uint64_t rtp_bytes = 0;
  {
    std::lock_guard<std::mutex> lock(probe_mutex_);
    avg_enc_ms = win_enc_ms_cnt_ > 0 ? (win_enc_ms_sum_ / static_cast<double>(win_enc_ms_cnt_)) : 0.0;
    rtp_bytes = win_rtp_bytes_;
    win_enc_ms_sum_ = 0.0;
    win_enc_ms_cnt_ = 0;
    win_rtp_bytes_ = 0;
  }

  const double recv_fps = static_cast<double>(received) / elapsed_sec;
  const double push_fps = static_cast<double>(pushed) / elapsed_sec;
  const double tx_mbps = (static_cast<double>(rtp_bytes) * 8.0) / (elapsed_sec * 1e6);

  if (!has_client && pushed == 0) {
    ROS_INFO("[Latency] recv=%.1ffps | render+ros=%.1fms | (waiting for RTSP client...)",
             recv_fps, avg_ros_ms);
    return;
  }

  const double jetson_total_ms = avg_ros_ms + avg_pack_ms + avg_enc_ms;
  ROS_INFO(
      "[Latency] fps=%.1f/%.1f | render+ros=%.1fms + pack=%.1fms + enc_rtp=%.1fms => jetson=%.1fms | "
      "tx=%.2fMbps (drop=%lu skip=%lu)",
      push_fps, recv_fps, avg_ros_ms, avg_pack_ms, avg_enc_ms, jetson_total_ms,
      tx_mbps, overwritten, skipped);
}

void RosToRtsp::pushLoop() {
  using Clock = std::chrono::steady_clock;
  // 留出 5% 抖动余量，避免上游 30.0fps 输入被轻微抖动误限频到 28fps
  const auto min_interval = std::chrono::microseconds(950000 / cfg_.fps);
  auto next_allowed = Clock::now();

  while (!stopping_.load()) {
    // 1. 事件驱动等待：只要有客户端就绪且收到新帧，立刻醒来（微秒级响应）
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait(lock, [this]() {
        return stopping_.load() ||
               (appsrc_ && need_data_ && latest_.msg && latest_.seq != last_pushed_seq_);
      });
      if (stopping_.load()) {
        break;
      }
    }

    // 2. 最大帧率上限保护
    if (Clock::now() < next_allowed) {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_until(lock, next_allowed, [this]() { return stopping_.load(); });
      if (stopping_.load()) {
        break;
      }
    }
    // 在打包前锚定下一帧允许时间，不把打包耗时叠加进帧间隔
    next_allowed = Clock::now() + min_interval;

    // 3. 在持锁期间快速拿到“快照”，随后立即解锁
    GstElementPtr local_src;
    FrameSlot frame;
    bool demand = false;
    uint32_t current_w = 0;
    uint32_t current_h = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!appsrc_ || !latest_.msg || latest_.seq == last_pushed_seq_) {
        continue;
      }
      local_src.reset(GST_ELEMENT(gst_object_ref(appsrc_.get())));
      frame = latest_;
      demand = need_data_;
      current_w = caps_width_;
      current_h = caps_height_;
    }

    // 4. 背压检查
    GstAppSrc* appsrc = GST_APP_SRC(local_src.get());
    if (!demand || gst_app_src_get_current_level_bytes(appsrc) > 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_pushed_seq_ = frame.seq;
      ++win_backpressure_;
      continue;
    }

    const uint32_t in_w = frame.msg->width;
    const uint32_t in_h = frame.msg->height;
    const std::size_t out_bytes = static_cast<std::size_t>(in_w) * in_h * 4;

    // 5. 若相机分辨率与当前 appsrc caps 不同，动态更新 caps
    if (in_w != current_w || in_h != current_h) {
      GstCapsPtr caps = makeBgrxCaps(in_w, in_h);
      gst_app_src_set_caps(appsrc, caps.get());
      gst_app_src_set_max_bytes(appsrc, out_bytes);
      std::lock_guard<std::mutex> lock(mutex_);
      if (appsrc_.get() == local_src.get()) {
        caps_width_ = in_w;
        caps_height_ = in_h;
      }
    }

    // 6. 分配 GstBuffer 并直接把 ROS 像素打包写入
    GstBufferPtr buffer(gst_buffer_new_allocate(nullptr, out_bytes, nullptr));
    GstMapInfo map;
    if (!gst_buffer_map(buffer.get(), &map, GST_MAP_WRITE)) {
      continue;
    }
    const bool ok = packImageToBgrx(*frame.msg, map.data);
    gst_buffer_unmap(buffer.get(), &map);

    if (!ok) {
      ROS_WARN_THROTTLE(5.0, "Unsupported ROS image encoding: %s", frame.msg->encoding.c_str());
      std::lock_guard<std::mutex> lock(mutex_);
      last_pushed_seq_ = frame.seq;
      continue;
    }

    GST_BUFFER_DURATION(buffer.get()) = GST_SECOND / static_cast<GstClockTime>(cfg_.fps);

    // 7. 推入 GStreamer：gst_app_src_push_buffer 会接管 buffer 所有权
    const GstFlowReturn ret = gst_app_src_push_buffer(appsrc, buffer.release());
    const double pack_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - frame.received_at).count();

    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_pushed_seq_ = frame.seq;
      if (ret == GST_FLOW_OK) {
        ++win_pushed_;
        win_pack_ms_sum_ += pack_ms;
      }
    }
    if (ret != GST_FLOW_OK && ret != GST_FLOW_FLUSHING) {
      ROS_WARN_THROTTLE(5.0, "appsrc push-buffer returned flow=%d", static_cast<int>(ret));
    }
  }
}

GstPadProbeReturn RosToRtsp::onAppsrcPadProbe(GstPad*, GstPadProbeInfo* info, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  GstBuffer* buf = GST_PAD_PROBE_INFO_BUFFER(info);
  if (buf && GST_BUFFER_PTS_IS_VALID(buf)) {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(self->probe_mutex_);
    auto& slot = self->pts_ring_[self->pts_ring_idx_];
    slot.pts = GST_BUFFER_PTS(buf);
    slot.enter_time = now;
    slot.counted = false;
    self->pts_ring_idx_ = (self->pts_ring_idx_ + 1) % self->pts_ring_.size();
  }
  return GST_PAD_PROBE_OK;
}

GstPadProbeReturn RosToRtsp::onPayPadProbe(GstPad*, GstPadProbeInfo* info, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  const auto now = std::chrono::steady_clock::now();

  auto process_buf = [self, &now](GstBuffer* buf) {
    if (!buf) {
      return;
    }
    self->win_rtp_bytes_ += static_cast<uint64_t>(gst_buffer_get_size(buf));
    const GstClockTime pts = GST_BUFFER_PTS(buf);
    if (GST_CLOCK_TIME_IS_VALID(pts)) {
      for (auto& slot : self->pts_ring_) {
        if (slot.pts == pts && !slot.counted) {
          const double enc_ms =
              std::chrono::duration<double, std::milli>(now - slot.enter_time).count();
          if (enc_ms >= 0.0 && enc_ms < 5000.0) {
            self->win_enc_ms_sum_ += enc_ms;
            ++self->win_enc_ms_cnt_;
          }
          slot.counted = true;
          break;
        }
      }
    }
  };

  std::lock_guard<std::mutex> lock(self->probe_mutex_);
  if (info->type & GST_PAD_PROBE_TYPE_BUFFER_LIST) {
    GstBufferList* list = GST_PAD_PROBE_INFO_BUFFER_LIST(info);
    if (list) {
      const guint n = gst_buffer_list_length(list);
      for (guint i = 0; i < n; ++i) {
        process_buf(gst_buffer_list_get(list, i));
      }
    }
  } else if (info->type & GST_PAD_PROBE_TYPE_BUFFER) {
    process_buf(GST_PAD_PROBE_INFO_BUFFER(info));
  }
  return GST_PAD_PROBE_OK;
}

void RosToRtsp::onMediaConfigure(GstRTSPMediaFactory*, GstRTSPMedia* media, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);

  GstElementPtr pipeline(gst_rtsp_media_get_element(media));
  GstElementPtr src(gst_bin_get_by_name(GST_BIN(pipeline.get()), "src"));
  if (!src) {
    ROS_ERROR("Cannot find appsrc named 'src' in RTSP pipeline");
    return;
  }

  uint32_t init_w = self->cfg_.width > 0 ? static_cast<uint32_t>(self->cfg_.width) : 1280;
  uint32_t init_h = self->cfg_.height > 0 ? static_cast<uint32_t>(self->cfg_.height) : 720;
  {
    std::lock_guard<std::mutex> lock(self->mutex_);
    if (self->latest_.msg) {
      init_w = self->latest_.msg->width;
      init_h = self->latest_.msg->height;
    }
  }

  GstCapsPtr caps = self->makeBgrxCaps(init_w, init_h);
  gst_app_src_set_caps(GST_APP_SRC(src.get()), caps.get());
  gst_app_src_set_max_bytes(GST_APP_SRC(src.get()), static_cast<guint64>(init_w) * init_h * 4);

  // 挂载轻量 Pad 探针，实时统计硬件转码 + H.264 编码 + RTP 切包耗时与实际出网码率
  if (GstPad* src_pad = gst_element_get_static_pad(src.get(), "src")) {
    gst_pad_add_probe(src_pad, GST_PAD_PROBE_TYPE_BUFFER, &RosToRtsp::onAppsrcPadProbe, self, nullptr);
    gst_object_unref(src_pad);
  }
  if (GstElementPtr pay(gst_bin_get_by_name(GST_BIN(pipeline.get()), "pay0")); pay) {
    if (GstPad* pay_pad = gst_element_get_static_pad(pay.get(), "src")) {
      const auto probe_mask = static_cast<GstPadProbeType>(
          GST_PAD_PROBE_TYPE_BUFFER | GST_PAD_PROBE_TYPE_BUFFER_LIST);
      gst_pad_add_probe(pay_pad, probe_mask, &RosToRtsp::onPayPadProbe, self, nullptr);
      gst_object_unref(pay_pad);
    }
  }

  g_signal_connect(src.get(), "need-data", G_CALLBACK(&RosToRtsp::onNeedData), self);
  g_signal_connect(src.get(), "enough-data", G_CALLBACK(&RosToRtsp::onEnoughData), self);
  g_signal_connect(media, "prepared", G_CALLBACK(&RosToRtsp::onMediaPrepared), self);
  g_signal_connect(media, "unprepared", G_CALLBACK(&RosToRtsp::onMediaUnprepared), self);

  {
    std::lock_guard<std::mutex> lock(self->probe_mutex_);
    for (auto& slot : self->pts_ring_) {
      slot.pts = GST_CLOCK_TIME_NONE;
      slot.counted = false;
    }
  }
  {
    std::lock_guard<std::mutex> lock(self->mutex_);
    self->appsrc_ = std::move(src);
    self->media_.reset(GST_RTSP_MEDIA(g_object_ref(media)));
    self->caps_width_ = init_w;
    self->caps_height_ = init_h;
    self->need_data_ = true;
    self->last_pushed_seq_ = 0;
  }
  self->cv_.notify_one();
  ROS_INFO("RTSP media configured (initial input %ux%u BGRx)", init_w, init_h);
}

void RosToRtsp::onDeepElementAdded(GstBin*, GstBin*, GstElement* element, gpointer) {
  if (!element) {
    return;
  }
  GstElementFactory* factory = gst_element_get_factory(element);
  if (!factory) {
    return;
  }
  const gchar* fname = gst_plugin_feature_get_name(GST_PLUGIN_FEATURE(factory));
  if (fname && std::string(fname).find("udpsink") != std::string::npos) {
    // 实时流已由上游 appsrc 按帧率节拍推送，关闭 multiudpsink 的时钟同步等待，
    // 避免编码完成的 RTP 包被额外扣留 ~15ms 才发出。
    g_object_set(element, "sync", FALSE, nullptr);
  }
}

void RosToRtsp::onMediaPrepared(GstRTSPMedia* media, gpointer user_data) {
  GstElementPtr elem(gst_rtsp_media_get_element(media));
  if (!elem) {
    return;
  }
  // 向上走到 GstRTSPServer 的顶层 media-pipeline，拦截随后挂载的 multiudpsink
  GstObject* root = GST_OBJECT(gst_object_ref(elem.get()));
  while (GstObject* parent = gst_object_get_parent(root)) {
    gst_object_unref(root);
    root = parent;
  }
  if (GST_IS_BIN(root)) {
    g_signal_connect(root, "deep-element-added", G_CALLBACK(&RosToRtsp::onDeepElementAdded), user_data);
  }
  gst_object_unref(root);
}

void RosToRtsp::onMediaUnprepared(GstRTSPMedia* media, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  std::lock_guard<std::mutex> lock(self->mutex_);
  if (self->media_.get() == media) {
    self->appsrc_.reset();
    self->media_.reset();
    self->need_data_ = false;
  }
  ROS_INFO("RTSP media unprepared (client disconnected or stream reset)");
}

void RosToRtsp::onNeedData(GstElement* src, guint, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  {
    std::lock_guard<std::mutex> lock(self->mutex_);
    if (self->appsrc_.get() == src) {
      self->need_data_ = true;
    }
  }
  self->cv_.notify_one();
}

void RosToRtsp::onEnoughData(GstElement* src, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  std::lock_guard<std::mutex> lock(self->mutex_);
  if (self->appsrc_.get() == src) {
    self->need_data_ = false;
  }
}

void RosToRtsp::onClientConnected(GstRTSPServer*, GstRTSPClient* client, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  GstRTSPConnection* conn = gst_rtsp_client_get_connection(client);
  const std::string ip = (conn && gst_rtsp_connection_get_ip(conn))
                             ? gst_rtsp_connection_get_ip(conn)
                             : "unknown";
  ROS_INFO("RTSP client connected: %s", ip.c_str());
  g_signal_connect(client, "play-request", G_CALLBACK(&RosToRtsp::onPlayRequest), self);
  g_signal_connect(client, "closed", G_CALLBACK(&RosToRtsp::onClientClosed), self);
}

void RosToRtsp::onPlayRequest(GstRTSPClient* client, GstRTSPContext*, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  GstRTSPConnection* conn = gst_rtsp_client_get_connection(client);
  const std::string ip = (conn && gst_rtsp_connection_get_ip(conn))
                             ? gst_rtsp_connection_get_ip(conn)
                             : "unknown";
  if (ip == "unknown") {
    return;
  }
  // 仅在真正 PLAY 开始拉流时替换同 IP 旧会话：
  // 1. 此时新客户端已完成 SETUP，共享媒体不会归零重建；
  // 2. 避免客户端发 OPTIONS/DESCRIBE 探测连接时误杀正在播放的流。
  GstRtspClientPtr old_client;
  auto it = self->clients_by_ip_.find(ip);
  if (it != self->clients_by_ip_.end() && it->second.get() != client) {
    old_client = std::move(it->second);
  }
  self->clients_by_ip_[ip].reset(GST_RTSP_CLIENT(g_object_ref(client)));
  if (old_client) {
    ROS_WARN("Duplicate RTSP PLAY from %s detected; closing previous session to prevent double streaming",
             ip.c_str());
    self->closeClientSessions(old_client.get());
  }
}

void RosToRtsp::onClientClosed(GstRTSPClient* client, gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  GstRTSPConnection* conn = gst_rtsp_client_get_connection(client);
  const std::string ip = (conn && gst_rtsp_connection_get_ip(conn))
                             ? gst_rtsp_connection_get_ip(conn)
                             : "unknown";
  auto it = self->clients_by_ip_.find(ip);
  if (it != self->clients_by_ip_.end() && it->second.get() == client) {
    self->clients_by_ip_.erase(it);
  }
  ROS_INFO("RTSP client disconnected: %s", ip.c_str());
}

gboolean RosToRtsp::onSessionPoolCleanup(gpointer user_data) {
  auto* self = static_cast<RosToRtsp*>(user_data);
  if (self->server_) {
    GstRtspSessionPoolPtr pool(gst_rtsp_server_get_session_pool(self->server_.get()));
    if (pool) {
      const guint removed = gst_rtsp_session_pool_cleanup(pool.get());
      if (removed > 0) {
        ROS_INFO("Cleaned up %u expired RTSP session(s)", removed);
      }
    }
  }
  return G_SOURCE_CONTINUE;
}

}  // namespace rtsp_publisher
