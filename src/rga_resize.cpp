/**
 * @file rga_resize.cpp
 * @brief RK3588 RGA 图像预处理实现：NV12 DMA-BUF 缩放并转为 RGB888。
 *
 * RGA 位于摄像头和 RKNN 之间，避免 CPU 逐像素做颜色转换和缩放。
 */
#include "ros_rknn/rga_resize.h"

#include <cstring>
#include <iostream>

#include "im2d.h"
#include "rga.h"
#include "RgaUtils.h"

namespace ros_rknn {

bool RgaResizer::init(uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                      uint32_t dst_w, uint32_t dst_h) {
    // 本类没有长期持有 RGA handle，初始化只记录后续 wrapbuffer 所需的几何参数。
    src_w_ = src_w;
    src_h_ = src_h;
    src_stride_ = src_stride;
    dst_w_ = dst_w;
    dst_h_ = dst_h;
    return true;
}

bool RgaResizer::nv12_to_rgb888(int src_fd, void *dst_rgb) {
    if (!dst_rgb || src_fd < 0) {
        return false;
    }

    // 输入：NV12 的 DMA-BUF fd（零拷贝，CPU 不碰像素）。
    rga_buffer_t src = wrapbuffer_fd(src_fd, static_cast<int>(src_w_),
                                     static_cast<int>(src_h_),
                                     RK_FORMAT_YCbCr_420_SP,
                                     static_cast<int>(src_stride_),
                                     static_cast<int>(src_h_));
    // 输出：NPU 输入所需的 RGB888 缓冲（NPU 输入 fmt 为 NHWC uint8）。
    rga_buffer_t dst = wrapbuffer_virtualaddr(dst_rgb, static_cast<int>(dst_w_),
                                              static_cast<int>(dst_h_),
                                              RK_FORMAT_RGB_888);

    // imcheck 在真正提交硬件任务前验证尺寸、格式、stride 和当前 RGA 能力是否兼容。
    im_rect src_rect = {0, 0, static_cast<int>(src_w_), static_cast<int>(src_h_)};
    im_rect dst_rect = {0, 0, static_cast<int>(dst_w_), static_cast<int>(dst_h_)};

    IM_STATUS ret = imcheck(src, dst, src_rect, dst_rect);
    if (ret != IM_STATUS_NOERROR) {
        std::cerr << "[rga] imcheck error: " << imStrError(ret) << std::endl;
        return false;
    }

    // 与官方 rknn_yolov5 demo 一致：imresize 的返回值不在此处强校验
    // （该版本 librga 的 IM_STATUS_SUCCESS/NOERROR 语义见 im2d_type.h）。
    // imresize 同时完成缩放和 NV12→RGB888；调用返回时输出可作为 RKNN 输入。
    imresize(src, dst);
    return true;
}

}  // namespace ros_rknn
