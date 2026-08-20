/**
 * @file v4l2_capture.h
 * @brief V4L2 摄像头采集封装（MPLANE / MMAP / NV12 / DMA-BUF）。
 * 参考 Sound_Source_Imager 的 stream_mode.cpp / drm_mode.cpp 采集链路：
 *   open -> VIDIOC_S_FMT -> VIDIOC_REQBUFS -> QUERYBUF+mmap -> EXPBUF -> QBUF
 *   -> STREAMON -> 循环 DQBUF / QBUF
 * 关键点：每个 buffer 通过 VIDIOC_EXPBUF 导出一个 DMA-BUF fd，
 * 供 DRM（零拷贝显示）和 RGA（缩放转 RGB 给 NPU）直接复用同一块物理内存。
 */
#ifndef ROS_RKNN_V4L2_CAPTURE_H
#define ROS_RKNN_V4L2_CAPTURE_H

#include <cstdint>
#include <vector>

#include "ros_rknn/common.h"

namespace ros_rknn {

class V4l2Capture {
public:
    V4l2Capture() = default;
    ~V4l2Capture() { release(); }

    V4l2Capture(const V4l2Capture &) = delete;
    V4l2Capture &operator=(const V4l2Capture &) = delete;

    // 初始化采集设备：设置 NV12 分辨率、申请并 mmap + 导出 buffer。
    // 返回 false 表示任一步失败，错误信息打到 stderr。
    bool init(const char *device, uint32_t width, uint32_t height, uint32_t count);

    // 开始采集（VIDIOC_STREAMON）。
    bool start();

    // 取出一帧（DQBUF）。成功返回 buffer 索引，超时/出错返回 -1。
    // timeout_ms：等待摄像头的超时时间。
    int dequeue(int timeout_ms);

    // 归还一帧（QBUF）。
    bool queue(uint32_t index);

    // 停止采集并释放 mmap / fd。
    void release();

    // 驱动实际返回的每行字节数（可能因对齐 > width）。
    uint32_t stride() const { return stride_; }
    // 第 index 个 buffer 的 DMA-BUF fd（供 DRM / RGA 使用）。
    int dma_fd(uint32_t index) const { return buffers_[index].dma_fd; }
    // 第 index 个 buffer 的 CPU 地址（NV12 数据）。
    void *data(uint32_t index) const { return buffers_[index].start; }
    // 所有 buffer（含 DRM 导入信息，由 DrmDisplay 填充 drm_handle / drm_fb_id）。
    std::vector<V4l2Buffer> &buffers() { return buffers_; }
    const std::vector<V4l2Buffer> &buffers() const { return buffers_; }
    // 底层 V4L2 fd（供 select / poll）。
    int fd() const { return fd_; }

private:
    int fd_ = -1;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t stride_ = 0;
    bool streaming_ = false;
    std::vector<V4l2Buffer> buffers_;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_V4L2_CAPTURE_H
