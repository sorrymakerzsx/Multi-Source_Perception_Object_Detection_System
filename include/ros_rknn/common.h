/**
 * @file common.h
 * @brief 采集与显示模块共享的默认配置和 buffer 元数据结构。
 * 摄像头 / DRM 的参数沿用 Sound_Source_Imager 的默认值：
 *   - 摄像头：/dev/video-camera0，NV12 1920x1080（IMX415）
 *   - 显示：  /dev/dri/card0
 */
#ifndef ROS_RKNN_COMMON_H
#define ROS_RKNN_COMMON_H

#include <cstddef>
#include <cstdint>

namespace ros_rknn {

// 摄像头 V4L2 设备节点（MPLANE / MMAP，NV12）
constexpr char kV4L2Device[] = "/dev/video-camera0";
// DRM/KMS 主设备
constexpr char kDrmDevice[] = "/dev/dri/card0";

// 采集分辨率（IMX415 默认 1080p）
constexpr uint32_t kFrameWidth = 1920;
constexpr uint32_t kFrameHeight = 1080;
// V4L2 缓冲个数（4 个轮转，保证零拷贝 DMA-BUF 显示时不抢帧）
constexpr uint32_t kBufferCount = 4;

// 一块 DRM dumb buffer：用于 ARGB8888 叠加层（检测框 / 文字）。
// CPU 通过 mmap(MAP_SHARED) 直写 pixels，显示控制器在下一个 vblank 自动扫到。
struct DumbBuffer {
    uint32_t handle = 0;   // GEM handle（创建 framebuffer / 释放时用）
    uint32_t pitch = 0;    // 每行字节数（>= width * 4）
    uint32_t size = 0;     // 整块 buffer 字节数
    uint32_t fb_id = 0;    // DRM framebuffer ID（给 drmModeSetPlane 用）
    uint32_t *pixels = nullptr;  // mmap 后的 CPU 像素首地址（ARGB8888）
};

// 一个 V4L2 视频帧的“双重身份”：
//   1. dma_fd / drm_handle / drm_fb_id：V4L2 -> DMA-BUF -> DRM 零拷贝显示；
//   2. start / length：CPU 直接访问该帧（目前主要用于调试 / 后续扩展）。
struct V4l2Buffer {
    int dma_fd = -1;           // VIDIOC_EXPBUF 导出的 DMA-BUF fd，供 DRM / RGA 使用
    uint32_t drm_handle = 0;   // DRM 导入 dma-buf 后得到的 GEM handle
    uint32_t drm_fb_id = 0;    // 与当前视频帧绑定的 DRM framebuffer ID
    void *start = nullptr;     // V4L2 MMAP 后的 CPU 虚拟地址（NV12 数据）
    size_t length = 0;         // 缓冲区字节长度
    uint32_t index = 0;        // V4L2 buffer 索引（0..kBufferCount-1）
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_COMMON_H
