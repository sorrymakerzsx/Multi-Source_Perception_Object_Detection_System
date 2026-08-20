/**
 * @file yolo_node.cpp
 * @brief ROS2 YOLO 节点实现：订阅帧描述，调用 RKNN 推理，再发布检测结果。
 *
 * 本文件不实现神经网络算法。它只把 ROS2 Message 与 RknnYolo 的 C++ 数据结构互相转换：
 *   Frame Topic -> DMA-BUF fd -> RknnYolo::detect() -> Detection 列表
 *   -> YoloResult Topic。
 */
#include "ros_rknn/yolo_node.h"

#include <functional>
#include <vector>

namespace ros_rknn {

YoloNode::YoloNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("yolo", options) {
    // 收到 camera/image 后，Executor 会调用 frame_callback()。
    // 深度 10 是 QoS 历史队列长度，不表示并发推理数。
    sub_ = create_subscription<ros_rknn::msg::Frame>(
        "camera/image", 10,
        std::bind(&YoloNode::frame_callback, this, std::placeholders::_1));
    // 推理完成后，把小体积的结构化检测框发布出去。
    pub_ = create_publisher<ros_rknn::msg::YoloResult>("yolo/detections", 10);
}

bool YoloNode::init(const std::string &model_path, const std::string &label_path,
                    uint32_t src_w, uint32_t src_h, uint32_t src_stride) {
    // 将模型加载、张量查询、RGA 配置等一次性工作交给算法封装类。
    return yolo_.init(model_path, label_path, src_w, src_h, src_stride);
}

void YoloNode::frame_callback(const ros_rknn::msg::Frame::SharedPtr msg) {
    // msg 没有携带图像像素；dma_fd 指向 V4L2 导出的同一块物理缓冲。
    // 这要求发布者和订阅者处于同一 Linux 进程，不能直接跨 DDS 网络使用该整数 fd。
    std::vector<Detection> dets;
    if (!yolo_.detect(msg->dma_fd, dets)) {
        return;
    }

    // 把内部 Detection 转换成 rosidl 根据 .msg 自动生成的 ROS2 C++ 消息。
    auto result = std::make_shared<ros_rknn::msg::YoloResult>();
    result->header.stamp = now();
    result->header.frame_id = "camera";
    result->boxes.reserve(dets.size());
    for (const auto &d : dets) {
        ros_rknn::msg::BoundingBox b;
        b.class_id = d.class_id;
        b.score = d.score;
        b.xmin = d.xmin;
        b.ymin = d.ymin;
        b.xmax = d.xmax;
        b.ymax = d.ymax;
        result->boxes.push_back(b);
    }
    // camera_display 节点订阅该 Topic，并在之后的视频帧上绘制最新结果。
    pub_->publish(*result);
}

}  // namespace ros_rknn
