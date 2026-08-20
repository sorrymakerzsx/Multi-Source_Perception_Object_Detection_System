/**
 * @file drm_display.cpp
 * @brief DRM/KMS 双 Plane 显示实现：NV12 视频 DMA-BUF + ARGB CPU 叠加层。
 *
 * 本文件只管理显示资源，不负责采集、推理或 ROS2 通信。
 */
#include "ros_rknn/drm_display.h"

#include <drm_fourcc.h>
#include <xf86drm.h>
#include <xf86drmMode.h>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cstring>
#include <iostream>

namespace ros_rknn {

namespace {

// 按名字查找 DRM property id（用于 rotation / ZPOS / alpha / blend）。
uint32_t get_property_id(int fd, drmModeObjectProperties *props, const char *name) {
    for (uint32_t i = 0; i < props->count_props; i++) {
        drmModePropertyRes *prop = drmModeGetProperty(fd, props->props[i]);
        if (prop) {
            bool matched = (std::strcmp(prop->name, name) == 0);
            uint32_t id = prop->prop_id;
            drmModeFreeProperty(prop);
            if (matched) {
                return id;
            }
        }
    }
    return 0;
}

// 按名字读取 DRM property 值（用于判断 plane 是 Primary 还是 Overlay）。
uint64_t get_property_value(int fd, drmModeObjectProperties *props, const char *name) {
    for (uint32_t i = 0; i < props->count_props; i++) {
        drmModePropertyRes *prop = drmModeGetProperty(fd, props->props[i]);
        if (prop) {
            bool matched = (std::strcmp(prop->name, name) == 0);
            drmModeFreeProperty(prop);
            if (matched) {
                return props->prop_values[i];
            }
        }
    }
    return 0;
}

bool plane_supports_format(drmModePlane *plane, uint32_t format) {
    // Plane 支持的像素格式由内核驱动枚举；不能假定任意 Plane 都能显示 NV12/ARGB。
    for (uint32_t j = 0; j < plane->count_formats; j++) {
        if (plane->formats[j] == format) {
            return true;
        }
    }
    return false;
}

void set_zpos(int fd, uint32_t plane_id, uint64_t zpos) {
    drmModeObjectProperties *props =
        drmModeObjectGetProperties(fd, plane_id, DRM_MODE_OBJECT_PLANE);
    if (!props) {
        return;
    }
    uint32_t id = get_property_id(fd, props, "ZPOS");
    if (!id) {
        id = get_property_id(fd, props, "zpos");
    }
    if (id) {
        drmModeObjectSetProperty(fd, plane_id, DRM_MODE_OBJECT_PLANE, id, zpos);
    }
    drmModeFreeObjectProperties(props);
}

}  // namespace

bool DrmDisplay::init(const char *device, uint32_t video_width, uint32_t video_height,
                      uint32_t video_stride) {
    video_width_ = video_width;
    video_height_ = video_height;
    video_stride_ = video_stride;

    drm_fd_ = open(device, O_RDWR | O_CLOEXEC);
    if (drm_fd_ < 0) {
        std::cerr << "[drm] failed to open " << device << std::endl;
        return false;
    }

    // DRM master 才能配置 KMS；Universal Planes 让用户态能枚举 Primary/Overlay Plane。
    drmSetMaster(drm_fd_);
    drmSetClientCap(drm_fd_, DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1);

    drmModeRes *res = drmModeGetResources(drm_fd_);
    if (!res) {
        std::cerr << "[drm] drmModeGetResources failed" << std::endl;
        release();
        return false;
    }

    // 找第一个已连接的 connector。
    drmModeConnector *conn = nullptr;
    for (int i = 0; i < res->count_connectors; i++) {
        conn = drmModeGetConnector(drm_fd_, res->connectors[i]);
        if (conn && conn->connection == DRM_MODE_CONNECTED) {
            break;
        }
        drmModeFreeConnector(conn);
        conn = nullptr;
    }
    if (!conn) {
        std::cerr << "[drm] no connected connector" << std::endl;
        drmModeFreeResources(res);
        release();
        return false;
    }

    drmModeEncoder *enc = drmModeGetEncoder(drm_fd_, conn->encoder_id);
    if (!enc) {
        std::cerr << "[drm] no encoder" << std::endl;
        drmModeFreeConnector(conn);
        drmModeFreeResources(res);
        release();
        return false;
    }

    // 采用第一个已连接 Connector 的首选 mode，并沿 Encoder 找到对应 CRTC。
    crtc_id_ = enc->crtc_id;
    mode_w_ = conn->modes[0].hdisplay;
    mode_h_ = conn->modes[0].vdisplay;

    int crtc_index = -1;
    for (int i = 0; i < res->count_crtcs; i++) {
        if (res->crtcs[i] == crtc_id_) {
            crtc_index = i;
            break;
        }
    }

    // 选 plane：视频层(NV12) 与叠加层(ARGB8888)。
    drmModePlaneRes *plane_res = drmModeGetPlaneResources(drm_fd_);
    if (plane_res) {
        // 视频层：优先已关联 crtc、其次 possible_crtcs 匹配，且支持 NV12。
        for (uint32_t i = 0; i < plane_res->count_planes && video_plane_id_ == 0; i++) {
            drmModePlane *plane = drmModeGetPlane(drm_fd_, plane_res->planes[i]);
            if (plane && plane->crtc_id == crtc_id_ &&
                plane_supports_format(plane, DRM_FORMAT_NV12)) {
                video_plane_id_ = plane->plane_id;
            }
            if (plane) drmModeFreePlane(plane);
        }
        for (uint32_t i = 0; i < plane_res->count_planes && video_plane_id_ == 0; i++) {
            drmModePlane *plane = drmModeGetPlane(drm_fd_, plane_res->planes[i]);
            if (plane && (plane->possible_crtcs & (1 << crtc_index)) &&
                plane_supports_format(plane, DRM_FORMAT_NV12)) {
                video_plane_id_ = plane->plane_id;
            }
            if (plane) drmModeFreePlane(plane);
        }

        // 叠加层：优先 Overlay 类型且支持 ARGB8888。
        for (uint32_t i = 0; i < plane_res->count_planes && overlay_plane_id_ == 0; i++) {
            drmModePlane *plane = drmModeGetPlane(drm_fd_, plane_res->planes[i]);
            if (plane && plane->plane_id != video_plane_id_ &&
                (plane->possible_crtcs & (1 << crtc_index)) &&
                plane_supports_format(plane, DRM_FORMAT_ARGB8888)) {
                drmModeObjectProperties *p =
                    drmModeObjectGetProperties(drm_fd_, plane->plane_id, DRM_MODE_OBJECT_PLANE);
                bool is_overlay = false;
                if (p) {
                    is_overlay = (get_property_value(drm_fd_, p, "type") == DRM_PLANE_TYPE_OVERLAY);
                    drmModeFreeObjectProperties(p);
                }
                if (is_overlay) {
                    overlay_plane_id_ = plane->plane_id;
                }
            }
            if (plane) drmModeFreePlane(plane);
        }
        // 回退：任意支持 ARGB8888 的非视频 plane。
        for (uint32_t i = 0; i < plane_res->count_planes && overlay_plane_id_ == 0; i++) {
            drmModePlane *plane = drmModeGetPlane(drm_fd_, plane_res->planes[i]);
            if (plane && plane->plane_id != video_plane_id_ &&
                (plane->possible_crtcs & (1 << crtc_index)) &&
                plane_supports_format(plane, DRM_FORMAT_ARGB8888)) {
                overlay_plane_id_ = plane->plane_id;
            }
            if (plane) drmModeFreePlane(plane);
        }
        drmModeFreePlaneResources(plane_res);
    }

    if (video_plane_id_ == 0) {
        std::cerr << "[drm] no NV12 video plane for CRTC " << crtc_id_ << std::endl;
        drmModeFreeEncoder(enc);
        drmModeFreeConnector(conn);
        drmModeFreeResources(res);
        release();
        return false;
    }

    // 创建叠加层 dumb buffer（全屏 ARGB8888）。
    if (overlay_plane_id_ != 0) {
        struct drm_mode_create_dumb create_arg = {0};
        create_arg.width = mode_w_;
        create_arg.height = mode_h_;
        create_arg.bpp = 32;
        if (drmIoctl(drm_fd_, DRM_IOCTL_MODE_CREATE_DUMB, &create_arg) == 0) {
            overlay_.handle = create_arg.handle;
            overlay_.pitch = create_arg.pitch;
            overlay_.size = create_arg.size;
            if (drmModeAddFB(drm_fd_, mode_w_, mode_h_, 24, 32, overlay_.pitch,
                             overlay_.handle, &overlay_.fb_id) == 0) {
                struct drm_mode_map_dumb map_arg = {0};
                map_arg.handle = overlay_.handle;
                if (drmIoctl(drm_fd_, DRM_IOCTL_MODE_MAP_DUMB, &map_arg) == 0) {
                    overlay_.pixels = reinterpret_cast<uint32_t *>(
                        mmap(nullptr, overlay_.size, PROT_READ | PROT_WRITE, MAP_SHARED,
                             drm_fd_, map_arg.offset));
                    overlay_ok_ = (overlay_.pixels != MAP_FAILED);
                }
            }
        }
    }

    drmModeFreeEncoder(enc);
    drmModeFreeConnector(conn);
    drmModeFreeResources(res);

    std::cout << "[drm] display " << mode_w_ << "x" << mode_h_ << ", crtc " << crtc_id_
              << ", video plane " << video_plane_id_;
    if (overlay_ok_) {
        std::cout << ", overlay plane " << overlay_plane_id_;
    }
    std::cout << std::endl;
    return true;
}

bool DrmDisplay::import_video_buffer(V4l2Buffer &buf) {
    // Prime 导入只建立 DRM 对同一 DMA-BUF 的引用，不复制像素。
    if (drmPrimeFDToHandle(drm_fd_, buf.dma_fd, &buf.drm_handle) < 0) {
        std::cerr << "[drm] drmPrimeFDToHandle failed for buffer " << buf.index << std::endl;
        return false;
    }

    // 单个连续 NV12 buffer：Y 从 offset 0 开始，UV 从 stride*height 开始；
    // 两个逻辑 plane 共用同一个 GEM handle。
    uint32_t handles[4] = {buf.drm_handle, buf.drm_handle, 0, 0};
    uint32_t pitches[4] = {video_stride_, video_stride_, 0, 0};
    uint32_t offsets[4] = {0, video_stride_ * video_height_, 0, 0};
    if (drmModeAddFB2(drm_fd_, video_width_, video_height_, DRM_FORMAT_NV12,
                      handles, pitches, offsets, &buf.drm_fb_id, 0) < 0) {
        std::cerr << "[drm] drmModeAddFB2 failed for buffer " << buf.index << std::endl;
        return false;
    }
    return true;
}

bool DrmDisplay::show_frame(const V4l2Buffer &buf) {
    if (drm_fd_ < 0 || video_plane_id_ == 0) {
        return false;
    }

    uint32_t dst_w = mode_w_;
    uint32_t dst_h = mode_h_;

    if (first_frame_) {
        // 首帧：完成 plane 属性设置与 framebuffer 绑定。
        drmModeObjectProperties *props =
            drmModeObjectGetProperties(drm_fd_, video_plane_id_, DRM_MODE_OBJECT_PLANE);
        if (props) {
            uint32_t rot = get_property_id(drm_fd_, props, "rotation");
            if (rot) {
                drmModeObjectSetProperty(drm_fd_, video_plane_id_, DRM_MODE_OBJECT_PLANE, rot, 0);
            }
            drmModeFreeObjectProperties(props);
        }

        drmModeSetPlane(drm_fd_, video_plane_id_, crtc_id_, buf.drm_fb_id, 0,
                        0, 0, dst_w, dst_h,
                        0, 0, video_width_ << 16, video_height_ << 16);
        set_zpos(drm_fd_, video_plane_id_, 1);

        if (overlay_ok_) {
            drmModeObjectProperties *tprops =
                drmModeObjectGetProperties(drm_fd_, overlay_plane_id_, DRM_MODE_OBJECT_PLANE);
            if (tprops) {
                uint32_t zpos = get_property_id(drm_fd_, tprops, "ZPOS");
                if (!zpos) zpos = get_property_id(drm_fd_, tprops, "zpos");
                if (zpos) {
                    drmModeObjectSetProperty(drm_fd_, overlay_plane_id_,
                                             DRM_MODE_OBJECT_PLANE, zpos, 2);
                }
                uint32_t alpha = get_property_id(drm_fd_, tprops, "alpha");
                if (alpha) {
                    drmModeObjectSetProperty(drm_fd_, overlay_plane_id_,
                                             DRM_MODE_OBJECT_PLANE, alpha, 65535);
                }
                uint32_t blend = get_property_id(drm_fd_, tprops, "pixel blend mode");
                if (blend) {
                    drmModeObjectSetProperty(drm_fd_, overlay_plane_id_,
                                             DRM_MODE_OBJECT_PLANE, blend, 1);
                }
                drmModeFreeObjectProperties(tprops);
            }
            drmModeSetPlane(drm_fd_, overlay_plane_id_, crtc_id_, overlay_.fb_id, 0,
                            0, 0, mode_w_, mode_h_,
                            0, 0, mode_w_ << 16, mode_h_ << 16);
        }
        first_frame_ = false;
    } else {
        // 后续帧只切换 video Plane 指向的 framebuffer；overlay 始终绑定同一 dumb buffer。
        drmModeSetPlane(drm_fd_, video_plane_id_, crtc_id_, buf.drm_fb_id, 0,
                        0, 0, dst_w, dst_h,
                        0, 0, video_width_ << 16, video_height_ << 16);
    }
    return true;
}

void DrmDisplay::release() {
    // 这里只释放本类直接映射/打开的资源；V4L2 buffer 的 dma_fd 由 V4l2Capture 管理。
    if (overlay_.pixels && overlay_.pixels != MAP_FAILED) {
        munmap(overlay_.pixels, overlay_.size);
        overlay_.pixels = nullptr;
    }
    if (drm_fd_ >= 0) {
        close(drm_fd_);
        drm_fd_ = -1;
    }
}

}  // namespace ros_rknn
