#include "rtsp_publisher/pixel_pack.hpp"

#include <cstring>

#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

namespace rtsp_publisher {

bool packImageToBgrx(const sensor_msgs::Image& msg, uint8_t* dst) {
  const uint32_t w = msg.width;
  const uint32_t h = msg.height;
  const uint8_t* src_base = msg.data.data();

  if (msg.encoding == "bgr8") {
    for (uint32_t y = 0; y < h; ++y) {
      const uint8_t* src = src_base + y * msg.step;
      uint8_t* out = dst + y * w * 4;
      uint32_t x = 0;
#ifdef __ARM_NEON
      const uint8x16_t alpha = vdupq_n_u8(255);
      for (; x + 16 <= w; x += 16) {
        const uint8x16x3_t bgr = vld3q_u8(src + 3 * x);
        uint8x16x4_t bgrx;
        bgrx.val[0] = bgr.val[0];
        bgrx.val[1] = bgr.val[1];
        bgrx.val[2] = bgr.val[2];
        bgrx.val[3] = alpha;
        vst4q_u8(out + 4 * x, bgrx);
      }
#endif
      for (; x < w; ++x) {
        out[4 * x + 0] = src[3 * x + 0];  // B
        out[4 * x + 1] = src[3 * x + 1];  // G
        out[4 * x + 2] = src[3 * x + 2];  // R
        out[4 * x + 3] = 255;             // x (填充字节)
      }
    }
    return true;
  }

  if (msg.encoding == "rgb8") {
    for (uint32_t y = 0; y < h; ++y) {
      const uint8_t* src = src_base + y * msg.step;
      uint8_t* out = dst + y * w * 4;
      uint32_t x = 0;
#ifdef __ARM_NEON
      const uint8x16_t alpha = vdupq_n_u8(255);
      for (; x + 16 <= w; x += 16) {
        const uint8x16x3_t rgb = vld3q_u8(src + 3 * x);
        uint8x16x4_t bgrx;
        bgrx.val[0] = rgb.val[2];  // B <- R/B 交换
        bgrx.val[1] = rgb.val[1];  // G
        bgrx.val[2] = rgb.val[0];  // R
        bgrx.val[3] = alpha;
        vst4q_u8(out + 4 * x, bgrx);
      }
#endif
      for (; x < w; ++x) {
        out[4 * x + 0] = src[3 * x + 2];  // B <- R/B 交换
        out[4 * x + 1] = src[3 * x + 1];  // G
        out[4 * x + 2] = src[3 * x + 0];  // R
        out[4 * x + 3] = 255;
      }
    }
    return true;
  }

  if (msg.encoding == "mono8") {
    for (uint32_t y = 0; y < h; ++y) {
      const uint8_t* src = src_base + y * msg.step;
      uint8_t* out = dst + y * w * 4;
      for (uint32_t x = 0; x < w; ++x) {
        const uint8_t v = src[x];
        out[4 * x + 0] = v;
        out[4 * x + 1] = v;
        out[4 * x + 2] = v;
        out[4 * x + 3] = 255;
      }
    }
    return true;
  }

  if (msg.encoding == "bgra8") {
    for (uint32_t y = 0; y < h; ++y) {
      std::memcpy(dst + y * w * 4, src_base + y * msg.step, w * 4);
    }
    return true;
  }

  if (msg.encoding == "rgba8") {
    for (uint32_t y = 0; y < h; ++y) {
      const uint8_t* src = src_base + y * msg.step;
      uint8_t* out = dst + y * w * 4;
      for (uint32_t x = 0; x < w; ++x) {
        out[4 * x + 0] = src[4 * x + 2];
        out[4 * x + 1] = src[4 * x + 1];
        out[4 * x + 2] = src[4 * x + 0];
        out[4 * x + 3] = src[4 * x + 3];
      }
    }
    return true;
  }

  return false;
}

}  // namespace rtsp_publisher
