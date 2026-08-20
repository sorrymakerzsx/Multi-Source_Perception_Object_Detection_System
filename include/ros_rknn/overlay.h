/**
 * @file overlay.h
 * @brief 最小化 ARGB8888 软件绘图库：清屏、矩形、填充和 ASCII 位图文字。
 *
 * 所有函数直接写 DRM dumb buffer，不申请图像对象，也不依赖 OpenCV/GUI 框架。
 */
#ifndef ROS_RKNN_OVERLAY_H
#define ROS_RKNN_OVERLAY_H

#include <cstdint>

#include "ros_rknn/common.h"

namespace ros_rknn {

// 用单一颜色清空有效区域。
void overlay_clear(DumbBuffer *buf, int width, int height, uint32_t color);

// 画空心矩形框（检测框）。thickness 为线宽（像素）。
void overlay_rect(DumbBuffer *buf, int width, int height, int x, int y, int w, int h,
                  uint32_t color, int thickness = 3);

// 画实心矩形（标签底色）。
void overlay_fill(DumbBuffer *buf, int width, int height, int x, int y, int w, int h,
                  uint32_t color);

// 在 (origin_x, origin_y) 画文本（8x8 位图字体 2x 放大为 16x16）。
void overlay_text(DumbBuffer *buf, int width, int height, int origin_x, int origin_y,
                  const char *str, uint32_t color);

}  // namespace ros_rknn

#endif  // ROS_RKNN_OVERLAY_H
