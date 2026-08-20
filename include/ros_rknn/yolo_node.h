/**
 * @file yolo_node.h
 * @brief YoloNode 声明：ROS2 Frame 消息与 RKNN YOLO 推理封装之间的适配层。
 *
 * 订阅：camera/image（ros_rknn/msg/Frame）
 * 发布：yolo/detections（ros_rknn/msg/YoloResult）
 * Frame 只携带同进程有效的 DMA-BUF fd，不包含图像像素。
 */
#ifndef ROS_RKNN_YOLO_NODE_H
#define ROS_RKNN_YOLO_NODE_H

#include <rclcpp/rclcpp.hpp>

#include <string>

#include "ros_rknn/msg/frame.hpp"
#include "ros_rknn/msg/yolo_result.hpp"
#include "ros_rknn/rknn_yolo.h"

namespace ros_rknn {

class YoloNode : public rclcpp::Node {
public:
    explicit YoloNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

    // 加载 RKNN 模型并配置 RGA；ROS 通信实体已在构造函数中创建。
    bool init(const std::string &model_path, const std::string &label_path,
              uint32_t src_w, uint32_t src_h, uint32_t src_stride);

private:
    // 由 Executor 调用。一次 callback 对应一次同步的预处理、NPU 推理和后处理。
    void frame_callback(const ros_rknn::msg::Frame::SharedPtr msg);

    RknnYolo yolo_;  // 与 ROS2 无关的算法/Runtime 封装
    rclcpp::Subscription<ros_rknn::msg::Frame>::SharedPtr sub_;
    rclcpp::Publisher<ros_rknn::msg::YoloResult>::SharedPtr pub_;
};

}  // namespace ros_rknn

#endif  // ROS_RKNN_YOLO_NODE_H
