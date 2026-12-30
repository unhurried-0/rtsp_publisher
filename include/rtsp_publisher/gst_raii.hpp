#pragma once

#include <glib.h>
#include <gst/gst.h>
#include <gst/rtsp-server/rtsp-server.h>

#include <memory>

namespace rtsp_publisher {

// 使用 std::unique_ptr + 自定义删除器封装 GStreamer / GLib 的 C 指针（RAII）。
// 好处：对象离开作用域时自动 unref，避免手写 C 代码时忘记释放导致内存泄漏。

struct GstObjectDeleter {
  void operator()(void* ptr) const {
    if (ptr) {
      gst_object_unref(ptr);
    }
  }
};

struct GObjectDeleter {
  void operator()(void* ptr) const {
    if (ptr) {
      g_object_unref(ptr);
    }
  }
};

struct GstCapsDeleter {
  void operator()(GstCaps* ptr) const {
    if (ptr) {
      gst_caps_unref(ptr);
    }
  }
};

struct GstBufferDeleter {
  void operator()(GstBuffer* ptr) const {
    if (ptr) {
      gst_buffer_unref(ptr);
    }
  }
};

struct GMainLoopDeleter {
  void operator()(GMainLoop* ptr) const {
    if (ptr) {
      g_main_loop_unref(ptr);
    }
  }
};

using GstElementPtr = std::unique_ptr<GstElement, GstObjectDeleter>;
using GstCapsPtr = std::unique_ptr<GstCaps, GstCapsDeleter>;
using GstBufferPtr = std::unique_ptr<GstBuffer, GstBufferDeleter>;
using GMainLoopPtr = std::unique_ptr<GMainLoop, GMainLoopDeleter>;
using GstRtspServerPtr = std::unique_ptr<GstRTSPServer, GObjectDeleter>;
using GstRtspMediaPtr = std::unique_ptr<GstRTSPMedia, GObjectDeleter>;
using GstRtspMountPointsPtr = std::unique_ptr<GstRTSPMountPoints, GObjectDeleter>;
using GstRtspClientPtr = std::unique_ptr<GstRTSPClient, GObjectDeleter>;
using GstRtspSessionPoolPtr = std::unique_ptr<GstRTSPSessionPool, GObjectDeleter>;

}  // namespace rtsp_publisher
