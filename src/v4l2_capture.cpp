/**
 * @file v4l2_capture.cpp
 * @brief V4L2 MPLANE/MMAP 采集与 DMA-BUF 导出实现。
 *
 * 生命周期：init() 申请并排队全部 buffer → start() 开流 → dequeue()/queue() 轮转
 * → release() 停流、解除 mmap 并关闭 fd。显示与推理共享这些 buffer，不复制 NV12 像素。
 */
#include "ros_rknn/v4l2_capture.h"

#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstring>
#include <iostream>

namespace ros_rknn {

namespace {
// 保留用于处理硬件对齐值；当前实现主要依赖驱动返回的 bytesperline。
inline uint32_t align_up(uint32_t v, uint32_t a) {
    return (v + a - 1) & ~(a - 1);
}
}  // namespace

bool V4l2Capture::init(const char *device, uint32_t width, uint32_t height, uint32_t count) {
    width_ = width;
    height_ = height;

    fd_ = open(device, O_RDWR | O_NONBLOCK, 0);
    if (fd_ < 0) {
        std::cerr << "[v4l2] failed to open " << device << std::endl;
        return false;
    }

    // 使用多平面采集 API，但 NV12 的 Y/UV 在本项目里按一个连续 plane 组织。
    struct v4l2_format fmt;
    std::memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = width_;
    fmt.fmt.pix_mp.height = height_;
    fmt.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12;
    fmt.fmt.pix_mp.field = V4L2_FIELD_ANY;
    fmt.fmt.pix_mp.num_planes = 1;
    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        std::cerr << "[v4l2] VIDIOC_S_FMT failed" << std::endl;
        release();
        return false;
    }

    // 驱动可因硬件对齐修改 stride，后续 DRM/RGA 必须使用驱动实际值而不是简单等于 width。
    stride_ = fmt.fmt.pix_mp.plane_fmt[0].bytesperline;
    if (stride_ == 0) {
        stride_ = width_;
    }

    // MMAP 模式由驱动分配采集内存，用户态映射后可访问，同时还能导出 DMA-BUF。
    struct v4l2_requestbuffers req;
    std::memset(&req, 0, sizeof(req));
    req.count = count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
        std::cerr << "[v4l2] VIDIOC_REQBUFS failed" << std::endl;
        release();
        return false;
    }

    // 驱动可能返回少于请求 count 的数量，因此以后实际 req.count 为准。
    buffers_.resize(req.count);
    for (uint32_t i = 0; i < req.count; ++i) {
        struct v4l2_plane planes[1];
        struct v4l2_buffer buf;
        std::memset(&buf, 0, sizeof(buf));
        std::memset(planes, 0, sizeof(planes));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        buf.m.planes = planes;
        buf.length = 1;

        if (ioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
            std::cerr << "[v4l2] VIDIOC_QUERYBUF " << i << " failed" << std::endl;
            release();
            return false;
        }

        // QUERYBUF 给出 mmap 偏移和长度；CPU 地址主要用于调试，主链路使用 dma_fd。
        V4l2Buffer &vb = buffers_[i];
        vb.index = i;
        vb.length = buf.m.planes[0].length;
        vb.start = mmap(nullptr, vb.length, PROT_READ | PROT_WRITE, MAP_SHARED,
                        fd_, buf.m.planes[0].m.mem_offset);
        if (vb.start == MAP_FAILED) {
            std::cerr << "[v4l2] mmap buffer " << i << " failed" << std::endl;
            vb.start = nullptr;
            release();
            return false;
        }

        // 导出 DMA-BUF fd：DRM 与 RGA 直接引用同一块物理内存，零拷贝。
        struct v4l2_exportbuffer expbuf;
        std::memset(&expbuf, 0, sizeof(expbuf));
        expbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        expbuf.index = i;
        expbuf.plane = 0;
        expbuf.flags = O_CLOEXEC | O_RDWR;
        if (ioctl(fd_, VIDIOC_EXPBUF, &expbuf) < 0) {
            std::cerr << "[v4l2] VIDIOC_EXPBUF " << i << " failed" << std::endl;
            release();
            return false;
        }
        vb.dma_fd = expbuf.fd;

        // STREAMON 前必须先把所有 buffer 放入驱动的待填充队列。
        if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
            std::cerr << "[v4l2] VIDIOC_QBUF " << i << " failed" << std::endl;
            release();
            return false;
        }
    }

    return true;
}

bool V4l2Capture::start() {
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
        std::cerr << "[v4l2] VIDIOC_STREAMON failed" << std::endl;
        return false;
    }
    streaming_ = true;
    return true;
}

int V4l2Capture::dequeue(int timeout_ms) {
    // 非阻塞设备配合 select：既可设置超时，也能让线程周期性检查停止条件。
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd_, &fds);
    struct timeval tv;
    tv.tv_sec = timeout_ms / 1000;
    tv.tv_usec = (timeout_ms % 1000) * 1000;

    int r = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
    if (r <= 0) {
        return -1;
    }

    struct v4l2_plane planes[1];
    struct v4l2_buffer buf;
    std::memset(&buf, 0, sizeof(buf));
    std::memset(planes, 0, sizeof(planes));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.m.planes = planes;
    buf.length = 1;

    // DQBUF 后，该索引对应的内存在 QBUF 前暂归应用持有。
    if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
        std::cerr << "[v4l2] VIDIOC_DQBUF failed" << std::endl;
        return -1;
    }
    return static_cast<int>(buf.index);
}

bool V4l2Capture::queue(uint32_t index) {
    // QBUF 把所有权交还驱动；之后摄像头可能覆盖该 buffer 的旧图像。
    struct v4l2_plane planes[1];
    struct v4l2_buffer buf;
    std::memset(&buf, 0, sizeof(buf));
    std::memset(planes, 0, sizeof(planes));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = index;
    buf.m.planes = planes;
    buf.length = 1;

    if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
        std::cerr << "[v4l2] VIDIOC_QBUF " << index << " failed" << std::endl;
        return false;
    }
    return true;
}

void V4l2Capture::release() {
    // release() 允许从初始化失败路径调用，因此每项资源都先检查是否有效。
    if (streaming_) {
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        ioctl(fd_, VIDIOC_STREAMOFF, &type);
        streaming_ = false;
    }
    for (auto &vb : buffers_) {
        if (vb.start && vb.start != MAP_FAILED) {
            munmap(vb.start, vb.length);
            vb.start = nullptr;
        }
        if (vb.dma_fd >= 0) {
            close(vb.dma_fd);
            vb.dma_fd = -1;
        }
    }
    buffers_.clear();
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

}  // namespace ros_rknn
