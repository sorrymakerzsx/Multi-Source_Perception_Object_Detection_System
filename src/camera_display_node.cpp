/**
 * @file camera_display_node.cpp
 * @brief 摄像头/显示 ROS2 节点：发布帧描述，接收检测框与 IMU，并完成画面叠加。
 *
 * 线程关系：
 *   - run() 由 main.cpp 创建的独立 std::thread 执行；
 *   - yolo_callback()/imu_callback() 由 MultiThreadedExecutor 执行；
 *   - mtx_ 保护两类回调写入、采集线程读取的“最新结果”快照。
 */
#include "ros_rknn/camera_display_node.h"

#include <sys/time.h>

#include <cstdio>
#include <cstring>
#include <functional>
#include <iostream>

#include "ros_rknn/overlay.h"

namespace ros_rknn {

CameraDisplayNode::CameraDisplayNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("camera_display", options) {
    // 本节点既是 Frame 的发布者，也是检测结果和 IMU 的订阅者。
    frame_pub_ = create_publisher<ros_rknn::msg::Frame>("camera/image", 10);
    yolo_sub_ = create_subscription<ros_rknn::msg::YoloResult>(
        "yolo/detections", 10,
        std::bind(&CameraDisplayNode::yolo_callback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu/data", 10,
        std::bind(&CameraDisplayNode::imu_callback, this, std::placeholders::_1));
}

bool CameraDisplayNode::init(const std::string &v4l2_device, const std::string &drm_device,
                             uint32_t width, uint32_t height, uint32_t buffer_count) {
    // init() 只做一次性资源准备；持续 DQBUF/QBUF 的循环位于 run()。
    width_ = width;
    height_ = height;

    if (!capture_.init(v4l2_device.c_str(), width, height, buffer_count)) {
        std::cerr << "[camera_display] v4l2 init failed" << std::endl;
        return false;
    }
    if (!display_.init(drm_device.c_str(), width, height, capture_.stride())) {
        std::cerr << "[camera_display] drm init failed" << std::endl;
        return false;
    }

    // 导入所有 V4L2 DMA-BUF 到 DRM，创建 NV12 framebuffer。
    for (auto &buf : capture_.buffers()) {
        if (!display_.import_video_buffer(buf)) {
            std::cerr << "[camera_display] import buffer " << buf.index << " failed" << std::endl;
            return false;
        }
    }

    // 叠加层初始化为全透明，避免首帧前显示脏数据。
    if (display_.overlay()) {
        overlay_clear(display_.overlay(), display_.display_width(), display_.display_height(),
                      0x00000000);
    }

    if (!capture_.start()) {
        std::cerr << "[camera_display] v4l2 start failed" << std::endl;
        return false;
    }
    return true;
}

void CameraDisplayNode::run() {
    // 该函数会阻塞，必须在独立线程运行，不能直接作为普通 ROS callback 调用。
    struct timeval last_time;
    gettimeofday(&last_time, nullptr);
    uint32_t frame_count = 0;
    char fps_text[32] = "FPS: --.-";

    while (running_) {
        int idx = capture_.dequeue(2000);
        if (idx < 0) {
            if (!running_) break;
            std::cerr << "[camera_display] dequeue timeout" << std::endl;
            continue;
        }

        const V4l2Buffer &vb = capture_.buffers()[idx];

        // 1) 发布帧描述。ROS 消息只有元数据，真正的 NV12 像素仍在 V4L2 buffer 中。
        // yolo 节点收到 fd 后直接交给 RGA，因此没有 1920x1080 像素拷贝。
        auto msg = std::make_shared<ros_rknn::msg::Frame>();
        msg->seq = seq_++;
        msg->buffer_index = idx;
        msg->dma_fd = vb.dma_fd;
        msg->width = width_;
        msg->height = height_;
        msg->stride = capture_.stride();
        frame_pub_->publish(*msg);

        // 2) DRM 零拷贝显示这一帧。
        display_.show_frame(vb);

        // 3) 叠加检测框 / IMU / FPS。
        frame_count++;
        struct timeval cur;
        gettimeofday(&cur, nullptr);
        double elapsed = (cur.tv_sec - last_time.tv_sec) +
                         (cur.tv_usec - last_time.tv_usec) / 1000000.0;
        if (elapsed >= 1.0) {
            std::snprintf(fps_text, sizeof(fps_text), "FPS: %.1f", frame_count / elapsed);
            frame_count = 0;
            last_time = cur;
        }
        draw_overlay(msg->seq, fps_text);

        // 4) 归还 V4L2 buffer。归还后驱动有权再次向该内存写入下一帧；当前实现依靠
        // 多 buffer 轮转给异步推理留出时间，生产级跨线程所有权可进一步增加完成确认/fence。
        capture_.queue(idx);
    }
}

void CameraDisplayNode::yolo_callback(const ros_rknn::msg::YoloResult::SharedPtr msg) {
    // 回调只更新快照，不在 Executor 线程里直接画屏，避免 ROS 回调与 DRM 操作互相阻塞。
    std::lock_guard<std::mutex> lk(mtx_);
    boxes_ = msg->boxes;
}

void CameraDisplayNode::imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // 当前 ImuNode 发布的是原始整数值，这里恢复为绘制层使用的 ImuSample。
    std::lock_guard<std::mutex> lk(mtx_);
    imu_sample_.gyro_x = static_cast<int32_t>(msg->angular_velocity.x);
    imu_sample_.gyro_y = static_cast<int32_t>(msg->angular_velocity.y);
    imu_sample_.gyro_z = static_cast<int32_t>(msg->angular_velocity.z);
    imu_sample_.accel_x = static_cast<int32_t>(msg->linear_acceleration.x);
    imu_sample_.accel_y = static_cast<int32_t>(msg->linear_acceleration.y);
    imu_sample_.accel_z = static_cast<int32_t>(msg->linear_acceleration.z);
    imu_valid_ = true;
}

void CameraDisplayNode::draw_overlay(uint32_t frame_index, const char *fps_text) {
    DumbBuffer *ov = display_.overlay();
    if (!ov) {
        return;
    }
    int dw = static_cast<int>(display_.display_width());
    int dh = static_cast<int>(display_.display_height());

    // 每帧清空为全透明，再重画。
    overlay_clear(ov, dw, dh, 0x00000000);

    // 采集帧 -> 显示区缩放。
    float sx = static_cast<float>(dw) / width_;
    float sy = static_cast<float>(dh) / height_;

    // 检测框 + 标签。锁内只复制共享快照，耗时绘图在解锁后完成，缩短回调等待时间。
    std::vector<ros_rknn::msg::BoundingBox> boxes;
    {
        std::lock_guard<std::mutex> lk(mtx_);
        boxes = boxes_;
    }
    for (const auto &b : boxes) {
        int x = static_cast<int>(b.xmin * sx);
        int y = static_cast<int>(b.ymin * sy);
        int w = static_cast<int>((b.xmax - b.xmin) * sx);
        int h = static_cast<int>((b.ymax - b.ymin) * sy);
        if (w < 1 || h < 1) continue;

        overlay_rect(ov, dw, dh, x, y, w, h, 0xFFFF0000, 3);

        char label[64];
        std::snprintf(label, sizeof(label), "cls%d %.2f", b.class_id, b.score);
        int lw = static_cast<int>(std::strlen(label)) * 16 + 4;
        int lh = 18;
        overlay_fill(ov, dw, dh, x, y - lh, lw, lh, 0xFFCC0000);
        overlay_text(ov, dw, dh, x + 2, y - lh + 1, label, 0xFFFFFFFF);
    }

    // FPS（左上角）。
    overlay_text(ov, dw, dh, 12, 12, fps_text, 0xFFFFFFFF);

    // IMU 原始值（左上角第二行）。
    char imu_text[128];
    {
        std::lock_guard<std::mutex> lk(mtx_);
        std::snprintf(imu_text, sizeof(imu_text), "G %d %d %d  A %d %d %d",
                      imu_sample_.gyro_x, imu_sample_.gyro_y, imu_sample_.gyro_z,
                      imu_sample_.accel_x, imu_sample_.accel_y, imu_sample_.accel_z);
    }
    overlay_text(ov, dw, dh, 12, 30, imu_text, 0xFF00FF00);

    (void)frame_index;
}

}  // namespace ros_rknn
