/**
 * @file overlay.cpp
 * @brief 直接写 DRM ARGB8888 dumb buffer 的轻量绘图函数实现。
 *
 * 像素采用 0xAARRGGBB；坐标写入统一经过 put_px() 裁剪，检测框越界不会写坏内存。
 */
#include "ros_rknn/overlay.h"

#include <algorithm>
#include <cstring>

#include "ros_rknn/font.h"

namespace ros_rknn {

namespace {

inline int stride_px(const DumbBuffer *buf) {
    // DRM pitch 的单位是字节，而 pixels 下标的单位是 uint32_t 像素。
    return static_cast<int>(buf->pitch / sizeof(uint32_t));
}

inline void put_px(DumbBuffer *buf, int width, int height, int x, int y, uint32_t c) {
    if (x < 0 || y < 0 || x >= width || y >= height) {
        return;
    }
    buf->pixels[y * stride_px(buf) + x] = c;
}

}  // namespace

void overlay_clear(DumbBuffer *buf, int width, int height, uint32_t color) {
    // 只清理有效显示宽高，行尾可能存在的 pitch 对齐填充无需绘制。
    int stride = stride_px(buf);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            buf->pixels[y * stride + x] = color;
        }
    }
}

void overlay_rect(DumbBuffer *buf, int width, int height, int x, int y, int w, int h,
                  uint32_t color, int thickness) {
    int t = std::max(1, thickness);
    // 上下两条横线
    for (int i = 0; i < t; ++i) {
        for (int dx = 0; dx < w; ++dx) {
            put_px(buf, width, height, x + dx, y + i, color);
            put_px(buf, width, height, x + dx, y + h - 1 - i, color);
        }
    }
    // 左右两条竖线
    for (int i = 0; i < t; ++i) {
        for (int dy = 0; dy < h; ++dy) {
            put_px(buf, width, height, x + i, y + dy, color);
            put_px(buf, width, height, x + w - 1 - i, y + dy, color);
        }
    }
}

void overlay_fill(DumbBuffer *buf, int width, int height, int x, int y, int w, int h,
                  uint32_t color) {
    for (int dy = 0; dy < h; ++dy) {
        for (int dx = 0; dx < w; ++dx) {
            put_px(buf, width, height, x + dx, y + dy, color);
        }
    }
}

void overlay_text(DumbBuffer *buf, int width, int height, int origin_x, int origin_y,
                  const char *str, uint32_t color) {
    int cursor_x = origin_x;
    int cursor_y = origin_y;
    while (*str) {
        char c = *str++;
        if (c < 32 || c > 127) {
            c = '?';
        }
        // font8x8 索引 0 对应 ASCII 32；每个源点扩展为 2x2，最终字符约为 16x16。
        const uint8_t *glyph = font8x8[c - 32];
        for (int y = 0; y < 8; ++y) {
            for (int x = 0; x < 8; ++x) {
                if (glyph[y] & (1 << (7 - x))) {
                    int px = cursor_x + x * 2;
                    int py = cursor_y + y * 2;
                    put_px(buf, width, height, px, py, color);
                    put_px(buf, width, height, px + 1, py, color);
                    put_px(buf, width, height, px, py + 1, color);
                    put_px(buf, width, height, px + 1, py + 1, color);
                }
            }
        }
        cursor_x += 16;
        if (cursor_x + 16 > width) {
            break;
        }
    }
}

}  // namespace ros_rknn
