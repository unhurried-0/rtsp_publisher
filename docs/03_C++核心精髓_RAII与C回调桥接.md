# 03. C++ 核心精髓：RAII 智能指针与 C 回调桥接

> **本章阅读目标**：结合 `include/rtsp_publisher/gst_raii.hpp` 和 `src/rtsp_node.cpp`，真正吃透从 Python 转到 C++ 最重要的两个思维跃迁：**RAII 资源管理**与 **C/C++ 回调互操作**。

---

## 第 1 章：为什么 C++ 需要 RAII？（告别内存泄漏）

在 Python 里，你创建一个 `Gst.Caps` 或 `Gst.Buffer`，用完不管它，垃圾回收器（GC）和 PyGObject 会帮你自动释放。

但 GStreamer 本身是一个 **纯 C 库**，它采用手动**引用计数（Reference Counting）**：
- 每创建一个对象（如 `gst_caps_from_string(...)`、`gst_buffer_new_allocate(...)`），引用计数为 `1`；
- 用完后，**你必须手动调用对应的释放函数**（`gst_caps_unref` / `gst_buffer_unref` / `gst_object_unref` / `g_object_unref`）。

如果用原始 C 风格写代码，很容易踩坑：
```cpp
// 反面教材：手写裸指针
GstCaps* caps = gst_caps_from_string("...");
if (some_error) {
  return;  // 糟糕！提前 return 忘了 gst_caps_unref(caps)，内存泄漏！
}
gst_app_src_set_caps(appsrc, caps);
gst_caps_unref(caps);
```
只要中间多了几个 `if (...) return;` 或抛出异常，释放代码就可能被跳过，程序跑几小时内存就涨爆了。

### C++ 的终极解法：**RAII（Resource Acquisition Is Initialization）**
一句话总结 RAII：**“把资源的生命周期绑定到栈对象的生命周期上——构造时获取，析构时自动释放。”**

无论函数是正常结束、中途 `return`、还是抛出异常，C++ 语言保证：**只要离开当前 `{ ... }` 作用域，所有局部对象的析构函数一定会按反序被自动调用！**

---

## 第 2 章：逐行拆解 `gst_raii.hpp`（`std::unique_ptr` 自定义删除器）

`std::unique_ptr<T>` 默认在析构时执行 `delete ptr;`。但 GStreamer 的对象不是用 `new` 创建的，不能 `delete`，必须用 `gst_caps_unref` 等 C 函数释放。

C++ 标准库允许给 `std::unique_ptr` 指定第二个模板参数——**自定义删除器（Custom Deleter）**。看 `include/rtsp_publisher/gst_raii.hpp`：

```cpp
struct GstCapsDeleter {
  void operator()(GstCaps* ptr) const {
    if (ptr) {
      gst_caps_unref(ptr);
    }
  }
};

using GstCapsPtr = std::unique_ptr<GstCaps, GstCapsDeleter>;
```

这里有三个非常优雅的 C++ 细节：
1. **函数对象（Functor）**：`GstCapsDeleter` 重载了 `operator()`，像函数一样被 `unique_ptr` 在析构时调用。
2. **零额外开销**：因为 `GstCapsDeleter` 是空结构体（没有成员变量），C++ 编译器利用“空基类优化（EBCO）”，让 `sizeof(GstCapsPtr) == sizeof(GstCaps*)`（就是 8 字节，和裸指针一模一样快！）。
3. **写出来的业务代码极其清爽**：
   ```cpp
   GstCapsPtr caps = makeBgrxCaps(in_w, in_h);
   gst_app_src_set_caps(appsrc, caps.get());
   // 离开作用域自动调用 gst_caps_unref，完全不可能忘！
   ```
   - `.get()`：借出内部裸指针给 C 函数用，**所有权仍然归 `unique_ptr`**。
   - `.reset(new_ptr)`：释放旧对象，接管新对象。
   - `std::move(src)`：把所有权从一个 `unique_ptr` 转移给另一个（原指针变空）。

---

## 第 3 章：所有权转移（Ownership Transfer）的两个关键陷阱

使用 C 库时，看文档一定要注意一个标注：**`transfer none`** vs **`transfer full`**！

| 含义 | GStreamer 例子 | 在我们代码里的写法 |
| --- | --- | --- |
| **`transfer none`**（只借用，不拿走所有权） | `gst_app_src_set_caps(appsrc, caps)` | 传 `caps.get()`，函数返回后由我们的 `GstCapsPtr` 自动 `unref`。 |
| **`transfer full`**（直接拿走你的所有权，由对方负责释放） | `gst_app_src_push_buffer(appsrc, buf)` | **必须传 `buffer.release()`！** |

看 `src/rtsp_node.cpp` 第 221 行：
```cpp
GstBufferPtr buffer(gst_buffer_new_allocate(nullptr, out_bytes, nullptr));
// ... 如果中间打包失败提前 continue，buffer 离开作用域会自动 gst_buffer_unref！

// 一切就绪，交给 GStreamer 管线：
const GstFlowReturn ret = gst_app_src_push_buffer(appsrc, buffer.release());
```
- **为什么这里必须用 `buffer.release()` 而不是 `buffer.get()`？**
  - `buffer.release()` 会交出裸指针并把自己置为 `nullptr`（放弃释放责任）。
  - 如果误写了 `buffer.get()`，GStreamer 消费完会 `unref` 一次，离开作用域时 `GstBufferPtr` 析构又会 `unref` 一次 → **双重释放（Double Free）直接崩溃！**
- 同理，在 `setupRtspServer()` 中：
  `gst_rtsp_mount_points_add_factory(mounts.get(), path, factory)` 也会接管 `factory` 的所有权，所以我们不给 `factory` 套 `unique_ptr`；而 `gst_rtsp_server_get_mount_points()` 返回的新引用需要调用方释放，所以用 `GstRtspMountPointsPtr` 托管。

---

## 第 4 章：为什么禁止拷贝？（`= delete`）

在 `include/rtsp_publisher/rtsp_node.hpp` 中有两行看似不起眼的代码：
```cpp
RosToRtsp(const RosToRtsp&) = delete;
RosToRtsp& operator=(const RosToRtsp&) = delete;
```
`RosToRtsp` 内部管理着网络端口、推帧线程和 `std::mutex`。这类“独一无二的资源管理类”逻辑上根本不可能被复制（总不能把同一个线程或端口拷贝成两份）。写上 `= delete` 后，如果不小心按值传参或赋值，**编译器会直接在编译期报错提醒你**。

---

## 第 5 章：C 回调怎么调回 C++ 成员函数？（`static` 跳板 + `user_data`）

这是几乎所有 C++ 新手对接 C 库（GStreamer / GLib / POSIX / CUDA）时遇到的第一道坎：

GStreamer 的 `g_signal_connect` 是纯 C 函数，它需要一个普通 C 函数指针作为回调，例如：
```c
void (*callback)(GstRTSPMediaFactory* factory, GstRTSPMedia* media, gpointer user_data);
```
**为什么不能直接把 C++ 类的普通成员函数 `&RosToRtsp::onMediaConfigure` 传进去？**
因为 C++ 的普通成员函数暗藏了一个隐式参数 **`this` 指针**，调用签名和 C 函数指针不兼容！

### 工业界标准解法：**`static` 成员函数 + `user_data` 跳板**

分两步看我们的 `src/rtsp_node.cpp`：

1. **注册回调时，把 `this` 当作最后一个参数 `user_data` 塞进去**：
   ```cpp
   g_signal_connect(factory, "media-configure",
                    G_CALLBACK(&RosToRtsp::onMediaConfigure),
                    this);  // <-- 把当前对象地址藏进 user_data
   ```
2. **回调被触发时，在 `static` 函数里把 `user_data` 还原回 `RosToRtsp*`**：
   ```cpp
   void RosToRtsp::onMediaConfigure(GstRTSPMediaFactory*, GstRTSPMedia* media, gpointer user_data) {
     auto* self = static_cast<RosToRtsp*>(user_data);
     // 现在就可以通过 self-> 访问当前对象的所有私有成员了！
     ...
   }
   ```
- **`static` 成员函数**没有隐式 `this` 参数，所以它的类型和普通 C 函数完全一致；同时它属于 `RosToRtsp` 类内部，可以直接访问 `self->mutex_`、`self->appsrc_` 等 `private` 成员！
- 注意类型转换用现代 C++ 的 **`static_cast<RosToRtsp*>(user_data)`**，而不用 C 风格的 `(RosToRtsp*)user_data`，意图更明确、安全性更高。

---

## 思考题

1. 看 `src/rtsp_node.cpp` 中 `onMediaConfigure()` 里有一句：`self->media_.reset(GST_RTSP_MEDIA(g_object_ref(media)));`。为什么要先 `g_object_ref(media)` 再交给 `self->media_`？如果不加 `g_object_ref` 会发生什么？
2. 在 `src/main.cpp` 中，`g_unix_signal_add(SIGINT, onUnixSignal, &node)` 用的也是同样的 `user_data` 跳板技巧，你能指出它怎么保证在 `onUnixSignal` 触发时 `&node` 指针一定还有效吗？
