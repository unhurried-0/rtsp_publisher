# 02. GStreamer 管线与 Jetson 硬编解码详解

> **本章阅读目标**：建立清晰的 GStreamer 心智模型，能看懂并自己设计低延迟硬件图传管线，彻底告别“盲猜参数”。

---

## 第 1 章：GStreamer 的 4 个核心概念

可以把 GStreamer 想象成一条**自动化工厂流水线**：

1. **Element（元件）**：流水线上的一个个工位，每个工位只干一件事：
   - **Source（源）**：产生数据，只有输出口（例如 `appsrc`——让我们的 C++ 代码手动往里塞帧）。
   - **Filter / Converter / Encoder（处理工位）**：有输入口也有输出口（例如 `nvvidconv`、`nvv4l2h264enc`、`h264parse`、`rtph264pay`）。
   - **Sink（槽）**：消耗数据，只有输入口（例如显示到屏幕、写文件，或在 RTSP Server 内部发往网络）。
2. **Pad（端口）**：每个元件身上的插口，数据从上游的 **SRC Pad（输出口）** 流向下游的 **SINK Pad（输入口）**。
3. **Caps（Capabilities，能力协商）**：两个工位对接前，必须说清楚“递过来的货是什么规格”。例如：
   ```text
   video/x-raw,format=BGRx,width=1280,height=720,framerate=15/1
   ```
   如果上游输出格式和下游支持的格式对不上，管线就会协商失败（`not-negotiated`）。`!` 号之间夹的 `video/x-raw(...)` 叫做 **Capsfilter**，相当于强制指定“这一段必须按这个规格交接”。
4. **Pipeline（管线）**：用 `!` 把一串元件串起来，整体统一控制状态（`NULL` → `READY` → `PAUSED` → `PLAYING`）。

---

## 第 2 章：逐段拆解我们的 Jetson 硬件图传管线

打开 `src/rtsp_node.cpp` 里的 `setupRtspServer()`，管线字符串虽然只有 7 段，但**每一个参数都有明确的工程目的**：

```text
( appsrc name=src is-live=true block=false format=time do-timestamp=true
! queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream
! nvvidconv
! video/x-raw(memory:NVMM),format=NV12[,width=W,height=H],framerate=FPS/1,pixel-aspect-ratio=1/1
! nvv4l2h264enc bitrate=6000000 control-rate=1 vbv-size=300000 preset-level=1 maxperf-enable=true
                profile=4 num-B-Frames=0 [qp-range=...] iframeinterval=FPS idrinterval=FPS
                insert-sps-pps=true insert-vui=true
! h264parse
! rtph264pay name=pay0 pt=96 config-interval=1 mtu=1200 )
```

下面逐个工位拆解：

### 工位 1：`appsrc`（C++ 代码与 GStreamer 的入口桥梁）
- `name=src`：给元件起名字，方便在 `onMediaConfigure` 里通过 `gst_bin_get_by_name(pipeline, "src")` 拿到它的指针。
- `is-live=true`：声明这是**实时直播源**（相机画面），而不是本地视频文件，让下游按实时时钟工作，不要拼命预读缓冲。
- `block=false`：缓冲区满时**不阻塞**我们的推帧线程（配合我们的背压检查直接跳过旧帧，绝不卡死）。
- `format=time` + `do-timestamp=true`：由 GStreamer 管线自己的运行时间自动给每帧打 PTS 时间戳（不要把 ROS 的墙上时间戳直接塞给 RTSP，容易和 RTSP 时钟打架）。

### 工位 2：`queue`（低延迟最关键的“防积压闸门”）
- **为什么必须放在编码器前面，而不是后面？**
  - 编码前丢掉一帧原始图像（`BGRx`），**完全不影响下一帧画面**；
  - 编码后（H.264 码流）帧与帧之间有参考依赖（P 帧依赖 I 帧），乱丢编码后的包会导致整秒花屏！
- `max-size-buffers=1 max-size-bytes=0 max-size-time=0`：队列里**最多只允许攒 1 帧**（字节和时间上限设为 0 表示不限制，只按帧数卡死）。
- `leaky=downstream`：如果这 1 个槽位满了而新帧又到了，**丢弃旧的（下游端），保留最新的**！这就从根源上杜绝了延迟越积越大的问题。

### 工位 3：`nvvidconv` + `video/x-raw(memory:NVMM),format=NV12,width=348,height=260`
- `nvvidconv` 调用 Jetson 硬件 **VIC** 引擎。
- **`memory:NVMM` 是什么？** NVIDIA Memory Management（硬件零拷贝 DMA 显存）。`nvvidconv` 把 CPU 内存里的 `BGRx` 读进去，直接在硬件里转成 `NV12` 并缩放到目标 `348×260`，结果留在 `NVMM` 里直接喂给紧挨着的 H.264 硬件编码器，中间不再拷贝回 CPU！
- 无论是 DAVIS346（`346×260`）还是 EVK（`1280×720`），经过这一步都会被统一硬件缩放到 H16 期望的 `348×260`（且宽高均为偶数，满足 NV12 要求）。

### 工位 4：`nvv4l2h264enc`（Jetson 硬件 H.264 编码器）
- `bitrate=4000000` + `control-rate=1`：CBR（恒定码率）4 Mbit/s，无线图传带宽可控，不易突发拥塞。
- `preset-level=1`：UltraFast 低延迟编码预设。
- **`profile=0`（Baseline）+ `num-B-Frames=0`（禁止 B 帧）**：
  - **为什么图传一定要关 B 帧？** B 帧需要同时参考“前面的帧”和“后面的帧”，编码器必须先多攒几帧才能编出当前帧，会白白增加几十到上百毫秒延迟！关闭 B 帧后每进来一帧立刻编码发出，同时 Baseline 兼容性最好，QGC / H16 / VLC 全支持。
- **`iframeinterval=15` + `idrinterval=15`**：每 15 帧（15fps 即每 **1 秒**）插入一个完整的 IDR 关键帧。如果无线链路丢包花屏或客户端中途重连，最多 1 秒就能立刻恢复清晰画面。
- **`insert-sps-pps=true` + `insert-vui=true`**：在每个关键帧前附带解码所需的元信息（SPS/PPS 参数集和帧率/时序信息 VUI），保证客户端随时连进来都能直接解码。

### 工位 5：`h264parse` + `rtph264pay`（码流规整与 RTP 网络封包）
- `h264parse`：把 H.264 裸流切分成规范的 NAL 单元边界，方便下游打包。
- `rtph264pay name=pay0`：**`pay0` 是 `GstRTSPMediaFactory` 规定的固定命名规则**（第 0 路媒体流必须叫 `pay0`，有音频就是 `pay1`），少写了这个名字 RTSP 就找不到输出流！
- `pt=96`：H.264 常用的动态 RTP Payload Type。
- `config-interval=1`：每 1 秒随关键帧重发一次 SPS/PPS（对 UDP 拉流尤为重要，客户端不需要只靠 RTSP DESCRIBE 就能解出画面）。
- `mtu=1400`：把每个 RTP 网络包限制在 1400 字节以内（小于以太网/无线常规 1500 字节 MTU），避免被 IP 层拆片，显著降低无线图传丢包率。

---

## 第 3 章：`GstRTSPServer` 的工作机制（按需建流）

很多初学者会困惑：**“节点刚启动时，为什么管线里还没有 `appsrc`？”**

因为 `GstRTSPServer` 是**按需建流（Lazy Construction）**的：

1. 启动节点时，`setupRtspServer()` 只是注册了一个“图纸”（`GstRTSPMediaFactory` + 管线字符串）到挂载点 `/stream=0`，并在 `8554` 端口开始监听。**此时硬件编码器根本没启动，几乎不耗 CPU/电！**
2. 当第一个客户端（如 H16 的 QGC 或 `ffmpeg`）连上来发 `DESCRIBE / SETUP` 请求时，Server 根据图纸创建真正的管线，然后触发 **`media-configure`** 信号，回调我们的 `onMediaConfigure()`：
   - 我们在这时拿到 `appsrc`，设置好初始 `caps` 和背压信号（`need-data` / `enough-data`），推帧线程才开始往里送帧。
3. 我们设置了 `gst_rtsp_media_factory_set_shared(factory, TRUE)`，如果第二个客户端同时连接，会**共享同一份硬件编码流**，不会重复编码。
4. 我们设置了 **`gst_rtsp_media_factory_set_latency(factory, 0)`**，去掉 RTSP Server 默认附加的 200 ms 抖动缓冲。
5. 当最后一个客户端断开时，RTSP 框架自动销毁媒体并触发 **`unprepared`** 信号，回调我们的 `onMediaUnprepared()` 清理 `appsrc_` 引用，等下次重连时重新走第 2 步，从而完美支持无限次断线重连！

> **一个重要避坑点**：不要像旧版 Python 代码那样在 `onMediaConfigure` 里手动调用 `pipeline.set_state(PLAYING)`，状态机完全交给 `GstRTSPMedia` 自己管理，否则容易在断线重连时卡死。

---

## 第 4 章：GStreamer 调试工具箱（强烈建议收藏）

以后调任何 GStreamer 管线，先用命令行工具验证，不要盲改代码：

1. **查某个插件支持什么格式与参数**（比如查 `nvvidconv` 或 `nvv4l2h264enc`）：
   ```bash
   gst-inspect-1.0 nvvidconv
   gst-inspect-1.0 nvv4l2h264enc
   ```
2. **命令行直接拉 RTSP 流并打印协商出的真实 Caps**（`-v` 非常有用）：
   ```bash
   gst-launch-1.0 -v rtspsrc location=rtsp://127.0.0.1:8554/stream=0 protocols=tcp latency=0 \
     ! rtph264depay ! h264parse ! nvv4l2decoder ! fakesink
   ```
3. **打开 GStreamer 内部日志查报错**（1=错误，2=警告，3=信息，4=调试）：
   ```bash
   GST_DEBUG=3 roslaunch rtsp_publisher evk_rtsp.launch bind_address:=127.0.0.1
   ```

---

## 思考题

1. 如果把管线里的 `queue` 从 `nvvidconv` 前面移到 `nvv4l2h264enc` 后面并保持 `leaky=downstream`，画面会出现什么现象？为什么？
2. 为什么我们在 `rtsp_node.cpp` 里，当 `in_w != current_w || in_h != current_h` 时只需要更新 `appsrc` 的 `caps`，而不需要重建整条管线？

---

## 第 5 章：无线图传实战调优要点（最终参数定型原因）

在 H16 真实无线空口联调中，我们把早期参数进一步打磨定型为当前版本（完整排错过程见第 06 篇）：

- **原生分辨率直出（`width=0, height=0`）**：当未指定宽高时，管线不向 `nvvidconv` 输出 caps 写死宽高，自动透传相机原生尺寸（EVK `1280×720`、DAVIS346 `346×260`）；需要降低空口码率时可通过 `--width` / `--height` 随时开启硬件缩放（如 `960×540`）。
- **CBR + 紧 `vbv-size = max(200000, bitrate / 20)`**：NVIDIA 默认 `vbv-size=4000000`（500 KB）在 VBR 下容易吐出 `328 KB` 巨型关键帧，在几毫秒内冲爆 H16 的 UDP 接收队列；收紧 VBV 后关键帧平稳压在 `33～53 KB`，彻底消除关键帧微突发丢包。
- **High Profile（`profile=4`）+ 无 B 帧（`num-B-Frames=0`）+ `preset-level=1` + `maxperf-enable=true`**：启用比 Baseline 效率高 25～35% 的 CABAC 熵编码，且不引入 B 帧延迟（同时保留 `--profile 0` 兼容开关）。
- **关闭 `GstRTSPServer` 内部 `multiudpsink` 冗余 `sync` 等待（2026-12-30 实测优化）**：`GstRTSPServer` 会在客户端拉流时动态挂载 `sync=true` 的 `multiudpsink`，强行扣留已编完的 RTP 包约 15 ms；通过 `prepared` + `deep-element-added` 将其设为 `sync=false` 并配合 `preset-level=1`（`UltraFastPreset`）与 ARM64 NEON 打包后，720p 机载编码出网耗时 `enc_rtp` 从 `20.8 ms` 骤降至 **`5.8 ~ 6.6 ms`**，机载端总延迟压至 **`9.8 ~ 21.9 ms`**（每 2 秒由 `appsrc`/`pay0` Pad 探针自动打印实时分段延迟）。
- **`mtu=1200`**：比 1400 更抗无线空口分片与干扰丢包。
- **`play-request` 阶段同 IP 去重 + 5 秒会话池清理**：彻底杜绝同一遥控器多软件（如后台 H16 助手 + QGC）导致的双倍发包。
