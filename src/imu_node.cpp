/**
 * @file imu_node.cpp
 * @brief ROS2 IMU 节点实现：定时读取 SH3001，并发布 sensor_msgs/Imu。
 *
 * 这是“硬件封装类”到“ROS2 接口”的适配层：ImuSh3001 只认识 Linux input_event，
 * ImuNode 则负责时间戳、frame_id、标准消息字段和 Topic 发布。
 */
#include "ros_rknn/imu_node.h"

#include <chrono>
#include <iostream>

namespace ros_rknn {

ImuNode::ImuNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("imu", options) {
    // 队列深度 10：订阅方短暂来不及处理时，ROS2 最多缓存 10 条消息。
    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    // 100Hz 采样，实际数据率受 sh3001 ODR 与驱动上报频率限制。
    timer_ = create_wall_timer(std::chrono::milliseconds(10),
                               std::bind(&ImuNode::timer_callback, this));
}

bool ImuNode::init() {
    // 构造 Node 时先创建 ROS 实体；init() 再执行可能失败的硬件设备发现。
    return imu_.open();
}

void ImuNode::timer_callback() {
    // 非阻塞读入最新事件（accel + gyro 都读），没有新数据就沿用上次采样。
    imu_.read(sample_);

    // sensor_msgs/Imu 是 ROS2 的标准消息，外部导航/记录节点无需依赖本包自定义类型。
    auto msg = sensor_msgs::msg::Imu();
    msg.header.stamp = now();
    msg.header.frame_id = "imu_link";

    // 陀螺仪 -> 角速度（原始值，见 README 关于量程换算）。
    msg.angular_velocity.x = static_cast<double>(sample_.gyro_x);
    msg.angular_velocity.y = static_cast<double>(sample_.gyro_y);
    msg.angular_velocity.z = static_cast<double>(sample_.gyro_z);

    // 加速度计 -> 线加速度（原始值）。
    msg.linear_acceleration.x = static_cast<double>(sample_.accel_x);
    msg.linear_acceleration.y = static_cast<double>(sample_.accel_y);
    msg.linear_acceleration.z = static_cast<double>(sample_.accel_z);

    // 无姿态融合，orientation 与协方差标为未知（-1）。
    msg.orientation_covariance.fill(-1.0);
    msg.angular_velocity_covariance.fill(-1.0);
    msg.linear_acceleration_covariance.fill(-1.0);

    // publish() 触发 ROS2 分发；本节点不关心当前是否已有订阅者。
    pub_->publish(msg);
}

}  // namespace ros_rknn
