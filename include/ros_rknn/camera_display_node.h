/**
 * @file camera_display_node.h
 * @brief CameraDisplayNode 声明：连接摄像头、DRM 与 ROS2 Topic 的系统中心节点。
 *
 * 职责：
 *   - V4L2 采集帧 -> 发布 camera/image（Frame，携带 DMA-BUF fd）；
 *   - 把采集帧 DRM 零拷贝显示到视频 plane；
 *   - 订阅 yolo/detections 与 imu/data，把检测框 / IMU / FPS 画到 ARGB 叠加层。
 *
 * 采集循环跑在独立线程（阻塞在 V4L2 select），与 ROS2 Executor 解耦。
 * ROS callback 和采集线程通过 mtx_ 保护的“最新值快照”交换检测框与 IMU 数据。
 */
#ifndef ROS_RKNN_CAMERA_DISPLAY_NODE_H
#define ROS_RKNN_CAMERA_DISPLAY_NODE_H

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include "ros_rknn/drm_display.h"
#include "ros_rknn/imu_sh3001.h"
#include "ros_rknn/msg/frame.hpp"
#include "ros_rknn/msg/yolo_result.hpp"
#include "ros_rknn/v4l2_capture.h"

namespace ros_rknn {

class CameraDisplayNode : public rclcpp::Node {
public:
    // options 由 main.cpp 传入，当前用于为组合节点开启 intra-process 通信。
    explicit CameraDisplayNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    // 初始化 V4L2/DRM，并预先把全部采集 DMA-BUF 导入 DRM。
    bool init(const std::string &v4l2_device, const std::string &drm_device,
              uint32_t width, uint32_t height, uint32_t buffer_count);

    // 采集 + 显示主循环（阻塞，放到独立 std::thread 里跑）。
    void run();

    // 原子地通知独立采集线程退出；可由主线程或信号处理路径调用。
    void request_stop() { running_ = false; }

private:
    void yolo_callback(const ros_rknn::msg::YoloResult::SharedPtr msg);
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void draw_overlay(uint32_t frame_index, const char *fps_text);

    V4l2Capture capture_;
    DrmDisplay display_;

    // ROS2 通信实体：发布帧元数据，订阅结构化推理结果与标准 IMU 消息。
    rclcpp::Publisher<ros_rknn::msg::Frame>::SharedPtr frame_pub_;
    rclcpp::Subscription<ros_rknn::msg::YoloResult>::SharedPtr yolo_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;

    // 以下状态由 Executor callback 写、采集线程读，必须由同一把锁保护。
    std::mutex mtx_;
    std::vector<ros_rknn::msg::BoundingBox> boxes_;
    ImuSample imu_sample_;
    bool imu_valid_ = false;

    // running_ 跨主线程/采集线程访问，使用原子变量避免数据竞争。
    std::atomic<bool> running_{true};
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t seq_ = 0;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_CAMERA_DISPLAY_NODE_H
