/**
 * @file rga_resize.h
 * @brief RGA 预处理封装：把 NV12 DMA-BUF 转成模型需要的 RGB888 尺寸。
 *
 * 输入侧由 RGA 直接导入 DMA-BUF，不经 CPU 复制；输出侧是 RKNN 输入使用的 CPU RGB 缓冲。
 */
#ifndef ROS_RKNN_RGA_RESIZE_H
#define ROS_RKNN_RGA_RESIZE_H

#include <cstdint>

namespace ros_rknn {

class RgaResizer {
public:
    RgaResizer() = default;
    ~RgaResizer() = default;

    // src_w/src_h/src_stride：NV12 采集帧的宽高与行跨距；dst_w/dst_h：缩放目标。
    bool init(uint32_t src_w, uint32_t src_h, uint32_t src_stride,
              uint32_t dst_w, uint32_t dst_h);

    // 把 src_fd 指向的 NV12 帧缩放并转为 RGB888，写入 dst_rgb（dst_w*dst_h*3 字节）。
    bool nv12_to_rgb888(int src_fd, void *dst_rgb);

private:
    // init() 保存的源/目标几何信息；类本身不拥有 src_fd 和 dst_rgb 的内存。
    uint32_t src_w_ = 0;
    uint32_t src_h_ = 0;
    uint32_t src_stride_ = 0;
    uint32_t dst_w_ = 0;
    uint32_t dst_h_ = 0;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_RGA_RESIZE_H
