/**
 * @file drm_display.h
 * @brief DRM/KMS 双 Plane 显示封装。
 *
 *   video plane  (NV12)：V4L2 的 DMA-BUF fd 直接导入 DRM（drmPrimeFDToHandle +
 *                         drmModeAddFB2），每帧 drmModeSetPlane 切换 framebuffer。
 *   overlay plane(ARGB)：DRM dumb buffer，CPU mmap 直写检测框 / 文字，
 *                         只 setPlane 一次，之后直写像素即上屏。
 *
 * 参考 Sound_Source_Imager 的 display/drm_mode.cpp。
 */
#ifndef ROS_RKNN_DRM_DISPLAY_H
#define ROS_RKNN_DRM_DISPLAY_H

#include <cstdint>
#include <vector>

#include "ros_rknn/common.h"

namespace ros_rknn {

class DrmDisplay {
public:
    DrmDisplay() = default;
    ~DrmDisplay() { release(); }

    DrmDisplay(const DrmDisplay &) = delete;
    DrmDisplay &operator=(const DrmDisplay &) = delete;

    // 初始化 DRM：找 connector/crtc、选 video plane(NV12) 与 overlay plane(ARGB)、
    // 创建叠加层 dumb buffer。video_width/height 为采集分辨率，video_stride 为 NV12 行跨距。
    bool init(const char *device, uint32_t video_width, uint32_t video_height,
              uint32_t video_stride);

    // 把一个 V4L2 buffer 的 DMA-BUF fd 导入 DRM，创建 NV12 framebuffer，
    // 把 drm_handle / drm_fb_id 写回 buf。所有 buffer 在 show_frame 前都须导入。
    bool import_video_buffer(V4l2Buffer &buf);

    // 把某帧显示到 video plane（drmModeSetPlane 切换 framebuffer）。
    // 首帧会额外完成 video plane 的 rotation/zpos 与 overlay plane 的绑定/属性设置。
    bool show_frame(const V4l2Buffer &buf);

    // 叠加层 dumb buffer（CPU 直写像素），无叠加 plane 时为 nullptr。
    DumbBuffer *overlay() { return overlay_ok_ ? &overlay_ : nullptr; }
    // 显示区域尺寸（即 connector 首选模式的分辨率）。
    uint32_t display_width() const { return mode_w_; }
    uint32_t display_height() const { return mode_h_; }

    void release();

private:
    int drm_fd_ = -1;
    uint32_t crtc_id_ = 0;
    uint32_t video_plane_id_ = 0;
    uint32_t overlay_plane_id_ = 0;
    uint32_t video_width_ = 0;
    uint32_t video_height_ = 0;
    uint32_t video_stride_ = 0;
    uint32_t mode_w_ = 0;
    uint32_t mode_h_ = 0;
    bool first_frame_ = true;
    bool overlay_ok_ = false;
    DumbBuffer overlay_;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_DRM_DISPLAY_H
