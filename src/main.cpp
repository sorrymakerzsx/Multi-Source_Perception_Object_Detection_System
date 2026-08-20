/**
 * @file main.cpp
 * @brief ROS_rknn 的装配入口：在一个进程内创建三个 ROS2 Node 并启动执行器。
 *
 * ROS2 只负责模块编排，实际采集、显示和推理由各节点内部的功能类完成：
 *
 *   imu_node         -> imu/data          (sensor_msgs/Imu)
 *   yolo_node        -> yolo/detections   (ros_rknn/YoloResult)
 *   camera_display_node -> camera/image   (ros_rknn/Frame, DMA-BUF fd)
 *                         + DRM 显示 + 叠加检测框/IMU/FPS
 *
 * 所有节点共用 MultiThreadedExecutor 并开启 intra-process 通信，
 * 摄像头帧以 DMA-BUF fd 形式在进程内传递，避免把整帧像素装入 ROS 消息。
 * 注意 fd 只在当前进程的文件描述符表内有效，因此三个节点不能随意拆成多进程。
 */
#include <rclcpp/rclcpp.hpp>

#include <csignal>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "ros_rknn/camera_display_node.h"
#include "ros_rknn/common.h"
#include "ros_rknn/imu_node.h"
#include "ros_rknn/yolo_node.h"

namespace {
// 信号处理函数不能方便地携带 C++ 对象参数，因此保存显示节点的全局共享指针，
// 仅用于把 Ctrl+C/SIGTERM 转换成采集线程可见的停止请求。
std::shared_ptr<ros_rknn::CameraDisplayNode> g_display;

void handle_signal(int) {
    if (g_display) {
        g_display->request_stop();
    }
}
}  // namespace

int main(int argc, char **argv) {
    // 普通位置参数依次覆盖：模型、标签、V4L2 设备、DRM 设备。
    // rclcpp::init() 仍会解析并移除 ROS2 自身的 --ros-args 参数。
    std::string model_path = "model/yolov5s-640-640.rknn";
    std::string label_path = "model/coco_80_labels_list.txt";
    std::string v4l2_device = ros_rknn::kV4L2Device;
    std::string drm_device = ros_rknn::kDrmDevice;

    if (argc >= 2) model_path = argv[1];
    if (argc >= 3) label_path = argv[2];
    if (argc >= 4) v4l2_device = argv[3];
    if (argc >= 5) drm_device = argv[4];

    // 初始化 ROS2 客户端库；完成后才能创建 Node、Publisher 和 Subscription。
    rclcpp::init(argc, argv);

    // 开启进程内通信。Frame 消息只传一组元数据，其中 dma_fd 必须保持在同一进程使用。
    rclcpp::NodeOptions opts;
    opts.use_intra_process_comms(true);

    // 三个对象是三个 ROS2 Node，但都属于本可执行文件的同一个 Linux 进程。
    auto imu_node = std::make_shared<ros_rknn::ImuNode>(opts);
    auto yolo_node = std::make_shared<ros_rknn::YoloNode>(opts);
    auto display_node = std::make_shared<ros_rknn::CameraDisplayNode>(opts);
    g_display = display_node;

    // IMU 是可选设备，初始化失败只降级运行；YOLO 和摄像头/显示是主链路，失败即退出。
    if (!imu_node->init()) {
        std::cerr << "[main] warning: IMU not found, continue without IMU" << std::endl;
    }

    if (!yolo_node->init(model_path, label_path, ros_rknn::kFrameWidth,
                         ros_rknn::kFrameHeight, ros_rknn::kFrameWidth)) {
        std::cerr << "[main] yolo init failed" << std::endl;
        rclcpp::shutdown();
        return -1;
    }

    if (!display_node->init(v4l2_device, drm_device, ros_rknn::kFrameWidth,
                            ros_rknn::kFrameHeight, ros_rknn::kBufferCount)) {
        std::cerr << "[main] camera/display init failed" << std::endl;
        rclcpp::shutdown();
        return -1;
    }

    // run() 内部阻塞等待 V4L2 帧，不能占用 Executor 的回调线程，所以单独启动线程。
    std::thread cam_thread([&display_node]() { display_node->run(); });

    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    // Executor 是 ROS2 的回调调度器。4 个工作线程可并发执行 YOLO 回调、IMU Timer
    // 以及显示节点接收检测结果/IMU 的回调。
    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(imu_node);
    exec.add_node(yolo_node);
    exec.add_node(display_node);
    // spin() 持续等待 Topic/Timer 事件，直到 rclcpp::shutdown() 或外部停止。
    exec.spin();

    // 无论因何离开 spin，都通知采集线程停止并 join，避免对象析构时仍访问硬件资源。
    display_node->request_stop();
    cam_thread.join();

    rclcpp::shutdown();
    return 0;
}
